//! Causal aviation fault-tree and anomaly root-cause attribution engine.
//! Correlates telemetry streams, failure injections, electrical/icing states, and
//! rotor/aerodynamic exceedances into directed causal chains with prioritized corrective checklists.

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use wd_aircraft::AircraftSpec;
use wd_sim::{AircraftSystemsState, CrashReason, FailureState, RigidBodyState, SimTelemetry};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultSeverity {
    Advisory,
    Caution,
    Warning,
    Catastrophic,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SystemAnomalyEvent {
    pub sim_time_s: f64,
    pub code: String,
    pub severity: FaultSeverity,
    pub subsystem: String,
    pub description: String,
    pub measured_value: f64,
    pub limit_value: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CausalFaultNode {
    pub node_id: String,
    pub root_cause_code: String,
    pub downstream_effects: Vec<String>,
    pub severity: FaultSeverity,
    pub first_observed_s: f64,
    pub occurrence_count: usize,
    pub mitigation_steps: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaultTreeReport {
    pub aircraft_id: String,
    pub sample_count: usize,
    pub peak_severity: FaultSeverity,
    pub health_score_pct: f64,
    pub anomalies: Vec<SystemAnomalyEvent>,
    pub causal_chains: Vec<CausalFaultNode>,
    pub crash_root_cause: Option<String>,
    pub summary_sha256: String,
}

#[derive(Debug, Clone, Default)]
struct ChainAccumulator {
    count: usize,
    first_t: f64,
    severity: Option<FaultSeverity>,
    effects: Vec<String>,
}

impl ChainAccumulator {
    fn record(&mut self, t: f64, sev: FaultSeverity, effect: &str) {
        if self.count == 0 {
            self.first_t = t;
        }
        self.count += 1;
        self.severity = Some(match self.severity {
            Some(prev) => prev.max(sev),
            None => sev,
        });
        if !self.effects.iter().any(|e| e == effect) {
            self.effects.push(effect.to_string());
        }
    }
}

/// Evaluates an ordered sequence of `(RigidBodyState, SimTelemetry, AircraftSystemsState, FailureState)`
/// snapshots to construct a causal fault-tree report with corrective checklists.
pub fn analyze_fault_tree(
    spec: &AircraftSpec,
    samples: &[(RigidBodyState, SimTelemetry, AircraftSystemsState, FailureState)],
) -> FaultTreeReport {
    let mut anomalies = Vec::new();
    let mut chains_map: std::collections::BTreeMap<&'static str, ChainAccumulator> =
        std::collections::BTreeMap::new();
    let mut peak = FaultSeverity::Advisory;
    let mut crash_reason = CrashReason::None;

    for (rb, tel, sys, fail) in samples {
        let t = tel.sim_time_s;
        if tel.crash != CrashReason::None {
            crash_reason = tel.crash;
        }

        // 1. Electrical bus cascade: Alternator failure -> low bus volts -> avionics/pitot loss
        if fail.alternator_failed || rb.bus_volts < 23.0 {
            let sev = if rb.bus_volts < 20.5 {
                FaultSeverity::Warning
            } else {
                FaultSeverity::Caution
            };
            peak = peak.max(sev);
            if anomalies.len() < 128 {
                anomalies.push(SystemAnomalyEvent {
                    sim_time_s: t,
                    code: "ELEC_BUS_UNDERVOLT".into(),
                    severity: sev,
                    subsystem: "Electrical".into(),
                    description: if fail.alternator_failed {
                        "Alternator offline; battery bus discharging under avionics load.".into()
                    } else {
                        "Main DC bus voltage sagging below 23.0 V nominal threshold.".into()
                    },
                    measured_value: rb.bus_volts,
                    limit_value: 24.0,
                });
            }
            let acc = chains_map.entry("FT_ELEC_DEPLETION").or_default();
            acc.record(t, sev, "Battery State-of-Charge Depletion");
            if rb.bus_volts < 21.0 {
                acc.record(t, FaultSeverity::Warning, "Primary Avionics & Pitot Heat Shed");
            }
        }

        // 2. Pitot / carburetor / wing icing hazard
        if fail.pitot_blocked || sys.pitot_ice_norm >= 0.6 || sys.carb_ice_norm >= 0.35 || sys.airframe_ice_norm >= 0.30 {
            let sev = if fail.pitot_blocked || sys.airframe_ice_norm >= 0.60 {
                FaultSeverity::Warning
            } else {
                FaultSeverity::Caution
            };
            peak = peak.max(sev);
            if anomalies.len() < 128 {
                anomalies.push(SystemAnomalyEvent {
                    sim_time_s: t,
                    code: "ICE_ACCRETION".into(),
                    severity: sev,
                    subsystem: "IceProtection".into(),
                    description: "Icing accretion degrading pitot pressure, induction throat, or airfoil CL_max.".into(),
                    measured_value: sys.airframe_ice_norm.max(sys.pitot_ice_norm).max(sys.carb_ice_norm),
                    limit_value: 0.25,
                });
            }
            let acc = chains_map.entry("FT_ICING_DEGRADATION").or_default();
            if fail.pitot_blocked || sys.pitot_ice_norm >= 0.6 {
                acc.record(t, FaultSeverity::Warning, "Frozen / Erroneous Indicated Airspeed");
            }
            if sys.carb_ice_norm >= 0.35 {
                acc.record(t, FaultSeverity::Caution, "Induction Manifold Power Loss");
            }
            if sys.airframe_ice_norm >= 0.30 {
                acc.record(t, sev, "Wing Parasite Drag Rise & Elevated Stall AoA Risk");
            }
        }

        // 3. Fuel exhaustion / imbalance / leak root cause
        let fuel_total = rb.total_fuel_kg();
        let cap = spec.fuel.total_capacity_kg().max(1.0);
        let asym = (rb.fuel_left_kg - rb.fuel_right_kg).abs();
        if fail.fuel_leak_kgps > 0.0 || (spec.propulsion.max_fuel_flow_kgps > 0.0 && fuel_total / cap < 0.08) || asym > cap * 0.22 {
            let sev = if fuel_total <= 2.0 && spec.propulsion.max_fuel_flow_kgps > 0.0 {
                FaultSeverity::Warning
            } else {
                FaultSeverity::Caution
            };
            peak = peak.max(sev);
            if anomalies.len() < 128 {
                anomalies.push(SystemAnomalyEvent {
                    sim_time_s: t,
                    code: "FUEL_CRITICAL_OR_IMBALANCE".into(),
                    severity: sev,
                    subsystem: "FuelSystem".into(),
                    description: "Fuel leak, critical reserve quantity (<8%), or lateral tank imbalance detected.".into(),
                    measured_value: fuel_total,
                    limit_value: cap * 0.08,
                });
            }
            let acc = chains_map.entry("FT_FUEL_STARVATION_RISK").or_default();
            if fail.fuel_leak_kgps > 0.0 {
                acc.record(t, FaultSeverity::Warning, "Uncommanded Fuel Quantity Decay");
            }
            if asym > cap * 0.22 {
                acc.record(t, FaultSeverity::Caution, "Roll Trim Moment From Lateral Fuel Imbalance");
            }
            if fuel_total <= 2.0 && spec.propulsion.max_fuel_flow_kgps > 0.0 {
                acc.record(t, FaultSeverity::Warning, "Flameout / Engine Power Loss Imminent");
            }
        }

        // 4. Rotorcraft governor / low RPM / Vortex Ring State cascade
        if spec.family.is_rotorcraft() && (tel.low_rotor_rpm_warning || tel.vrs_warning || fail.rotor_governor_failed) {
            let sev = if tel.low_rotor_rpm_warning || tel.vrs_warning {
                FaultSeverity::Warning
            } else {
                FaultSeverity::Caution
            };
            peak = peak.max(sev);
            if anomalies.len() < 128 {
                anomalies.push(SystemAnomalyEvent {
                    sim_time_s: t,
                    code: "ROTOR_RPM_OR_VRS".into(),
                    severity: sev,
                    subsystem: "RotorDrive".into(),
                    description: "Main rotor underspeed, governor failure, or Vortex Ring State settling detected.".into(),
                    measured_value: tel.rotor_rpm_pct,
                    limit_value: 92.0,
                });
            }
            let acc = chains_map.entry("FT_ROTOR_ENERGY_LOSS").or_default();
            if fail.rotor_governor_failed {
                acc.record(t, FaultSeverity::Caution, "Manual Throttle Correlator Required");
            }
            if tel.low_rotor_rpm_warning {
                acc.record(t, FaultSeverity::Warning, "Main Rotor Stall Margin Depleted");
            }
            if tel.vrs_warning {
                acc.record(t, FaultSeverity::Warning, "Settling With Power (VRS) Unarrested Sink");
            }
        }

        // 5. Aerodynamic & structural envelope exceedance
        if !tel.on_ground && (tel.stall_warning || tel.overspeed_warning || tel.load_factor_g > spec.limits.max_g_pos * 0.92 || tel.load_factor_g < spec.limits.max_g_neg * 0.92) {
            let sev = if tel.load_factor_g > spec.limits.max_g_pos || tel.ias_kt > spec.limits.vne_kt {
                FaultSeverity::Catastrophic
            } else {
                FaultSeverity::Warning
            };
            peak = peak.max(sev);
            if anomalies.len() < 128 {
                anomalies.push(SystemAnomalyEvent {
                    sim_time_s: t,
                    code: "ENVELOPE_EXCEEDANCE".into(),
                    severity: sev,
                    subsystem: "AirframeAero".into(),
                    description: "Stall angle, Vne overspeed, or structural load factor limit approached/exceeded.".into(),
                    measured_value: tel.load_factor_g,
                    limit_value: spec.limits.max_g_pos,
                });
            }
            let acc = chains_map.entry("FT_AERODYNAMIC_EXCEEDANCE").or_default();
            if tel.stall_warning {
                acc.record(t, FaultSeverity::Warning, "Wing Separation & High Sink Departure Risk");
            }
            if tel.overspeed_warning {
                acc.record(t, FaultSeverity::Warning, "Flutter & Control Surface Reversal Risk");
            }
            if tel.load_factor_g > spec.limits.max_g_pos {
                acc.record(t, FaultSeverity::Catastrophic, "Primary Wing Spar Structural Over-G");
            }
        }

        // 6. Thermal brake fade on rejected takeoff / heavy braking
        if sys.brake_temp_left_c > 320.0 || sys.brake_temp_right_c > 320.0 {
            peak = peak.max(FaultSeverity::Caution);
            if anomalies.len() < 128 {
                anomalies.push(SystemAnomalyEvent {
                    sim_time_s: t,
                    code: "BRAKE_THERMAL_FADE".into(),
                    severity: FaultSeverity::Caution,
                    subsystem: "LandingGear".into(),
                    description: "Wheel brake assembly above 320 C; thermal fade reducing friction coefficient.".into(),
                    measured_value: sys.brake_temp_left_c.max(sys.brake_temp_right_c),
                    limit_value: 320.0,
                });
            }
            chains_map
                .entry("FT_BRAKE_OVERHEAT")
                .or_default()
                .record(t, FaultSeverity::Caution, "Reduced Stopping Deceleration & Fuse-Plug Deflation Risk");
        }
    }

    if crash_reason != CrashReason::None {
        peak = FaultSeverity::Catastrophic;
    }

    let causal_chains: Vec<CausalFaultNode> = chains_map
        .into_iter()
        .enumerate()
        .map(|(idx, (code, acc))| CausalFaultNode {
            node_id: format!("NODE-{:02}", idx + 1),
            root_cause_code: code.to_string(),
            downstream_effects: acc.effects,
            severity: acc.severity.unwrap_or(FaultSeverity::Advisory),
            first_observed_s: acc.first_t,
            occurrence_count: acc.count,
            mitigation_steps: mitigations_for(code, spec.family.is_rotorcraft()),
        })
        .collect();

    let crash_root_cause = match crash_reason {
        CrashReason::None => None,
        CrashReason::HardLanding => Some("Excessive vertical sink at touchdown exceeding landing gear absorption envelope.".into()),
        CrashReason::TailOrWingStrike => Some("Excessive pitch/bank attitude near surface causing tail/wingtip impact.".into()),
        CrashReason::GearUpGroundImpact => Some("Touchdown completed with retractable landing gear retracted.".into()),
        CrashReason::StructuralOverG => Some("Aerodynamic maneuver load exceeded certified positive/negative G envelope.".into()),
        CrashReason::TerrainCollision => Some("Unarrested descent into rising terrain / off-airport obstacle.".into()),
    };

    let penalty = causal_chains
        .iter()
        .map(|c| match c.severity {
            FaultSeverity::Advisory => 2.0,
            FaultSeverity::Caution => 9.0,
            FaultSeverity::Warning => 22.0,
            FaultSeverity::Catastrophic => 55.0,
        })
        .sum::<f64>();
    let health_score_pct = if crash_reason != CrashReason::None {
        0.0
    } else {
        (100.0 - penalty).clamp(0.0, 100.0)
    };

    let digest_in = serde_json::to_vec(&(&spec.id, samples.len(), &causal_chains, &crash_root_cause)).unwrap_or_default();
    let d = Sha256::digest(&digest_in);
    let summary_sha256: String = d.iter().map(|b| format!("{:02x}", b)).collect();

    FaultTreeReport {
        aircraft_id: spec.id.clone(),
        sample_count: samples.len(),
        peak_severity: peak,
        health_score_pct,
        anomalies,
        causal_chains,
        crash_root_cause,
        summary_sha256,
    }
}

fn mitigations_for(code: &str, is_rotor: bool) -> Vec<String> {
    match code {
        "FT_ELEC_DEPLETION" => vec![
            "Verify Alternator/Generator Field breaker and cycle ALT switch once.".into(),
            "Shed non-essential cabin and secondary avionics buses to preserve COM1/NAV1.".into(),
            "Execute precautionary landing at nearest suitable airport while battery >= 20V.".into(),
        ],
        "FT_ICING_DEGRADATION" => vec![
            "Select PITOT HEAT ON, CARBO/INDUCTION HEAT ON, and AIRFRAME DEICE ON immediately.".into(),
            "Exit visible freezing moisture by climbing or descending into positive OAT air.".into(),
            "Use pitch-plus-power target tables if IAS indication appears frozen.".into(),
        ],
        "FT_FUEL_STARVATION_RISK" => vec![
            "Verify fuel selector position and crossfeed from fuller wing tank to arrest roll trim drift.".into(),
            "Reduce cruise power to maximum-range setting and divert to nearest suitable runway.".into(),
        ],
        "FT_ROTOR_ENERGY_LOSS" => vec![
            "Lower collective immediately to maintain rotor RPM inside green arc (95-103%).".into(),
            "If descending < 30 kt IAS at >= 500 fpm sink (VRS), pitch nose forward out of downwash before adding collective.".into(),
            if is_rotor {
                "Prepare stabilized touchdown autorotation flare into surface wind.".into()
            } else {
                "Stabilize RPM governor.".into()
            },
        ],
        "FT_AERODYNAMIC_EXCEEDANCE" => vec![
            "Unload back-pressure immediately to recover positive stall margin and reduce load factor toward 1.0 G.".into(),
            "Reduce power and extend speedbrakes only within placarded Vno/Vne envelope.".into(),
        ],
        "FT_BRAKE_OVERHEAT" => vec![
            "Release wheel brakes, clear active runway safely, and taxi slowly for airflow cooling.".into(),
            "Maintain minimum 15-minute cooling interval before subsequent takeoff roll.".into(),
        ],
        _ => vec!["Follow Abnormal/Emergency Checklist in Windward Deck Flight Manual.".into()],
    }
}
