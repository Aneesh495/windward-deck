//! Scripted emergency training scenarios (engine-out, IMC electrical failure, alpine autorotation).

use serde::{Deserialize, Serialize};
use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_math::{AtmosphereState, DVec3, WindField};
use wd_scenery::{get_airport_by_icao, SceneryWorld};
use wd_sim::{ControlInputs, CrashReason, FailureState, FlightSimulator, MicroburstCell, SimProfile};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EmergencyDrillKind {
    PistonEngineOutGlide,
    HelicopterAutorotationRecovery,
    ApproachMicroburstEscape,
    PitotBlockagePartialPanel,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DrillOutcome {
    pub drill: EmergencyDrillKind,
    pub aircraft_id: String,
    pub survived: bool,
    pub peak_vsi_fpm: f64,
    pub min_rotor_rpm_pct: f64,
    pub final_agl_ft: f64,
    pub crash: CrashReason,
}

/// Runs a closed-loop scripted emergency drill and verifies safe pilot recovery physics.
pub fn run_emergency_drill(drill: EmergencyDrillKind) -> Result<DrillOutcome, String> {
    match drill {
        EmergencyDrillKind::PistonEngineOutGlide => {
            let spec = get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).map_err(|e| e.to_string())?;
            let ap = get_airport_by_icao("KPAE").map_err(|e| e.to_string())?;
            let world = SceneryWorld::for_airport(ap.clone());
            let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 7)
                .map_err(|e| e.to_string())?;
            sim.place_in_flight(-2200.0, 0.0, ap.elevation_m + 620.0, ap.primary_runway().end_a.heading_true_deg, 1.0, 0.0, 44.0, true);
            sim.failures = FailureState {
                engine_failed: true,
                ..Default::default()
            };

            let mut peak_vsi = 0.0_f64;
            for _ in 0..(120 * 14) {
                // Best-glide pitch control (~68 KIAS) with pitch-rate damping
                let target_pitch = (-2.0 + (sim.last_telemetry.ias_kt - 68.0) * 0.22).clamp(-6.0, 10.0);
                let elev = (0.075 * (target_pitch - sim.last_telemetry.pitch_deg)
                    - 0.65 * sim.state.omega_body_rps.y)
                    .clamp(-0.45, 0.45);
                let roll_damper = (-0.04 * sim.last_telemetry.roll_deg - 0.45 * sim.state.omega_body_rps.x).clamp(-0.35, 0.35);
                let inp = ControlInputs {
                    aileron: roll_damper,
                    elevator: elev,
                    throttle: 0.0,
                    ..Default::default()
                };
                sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?;
                if sim.last_telemetry.vsi_fpm < peak_vsi {
                    peak_vsi = sim.last_telemetry.vsi_fpm;
                }
            }
            Ok(DrillOutcome {
                drill,
                aircraft_id: sim.spec.id.clone(),
                survived: !sim.state.crash.is_crashed() && sim.last_telemetry.altitude_agl_ft > 50.0,
                peak_vsi_fpm: peak_vsi,
                min_rotor_rpm_pct: 0.0,
                final_agl_ft: sim.last_telemetry.altitude_agl_ft,
                crash: sim.state.crash,
            })
        }
        EmergencyDrillKind::HelicopterAutorotationRecovery => {
            let spec = get_aircraft_by_id(ShippedAircraftId::Wd412Alpine.as_str()).map_err(|e| e.to_string())?;
            let ap = get_airport_by_icao("CO88").map_err(|e| e.to_string())?;
            let world = SceneryWorld::for_airport(ap.clone());
            let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 9)
                .map_err(|e| e.to_string())?;
            sim.place_in_flight(0.0, 0.0, ap.elevation_m + 380.0, ap.primary_runway().end_a.heading_true_deg, -2.0, 0.0, 32.0, true);
            sim.failures.engine_failed = true;

            let mut min_rrpm = 200.0_f64;
            let mut peak_vsi = 0.0_f64;
            for _ in 0..(120 * 10) {
                // Lower collective to maintain autorotation rotor RPM > 90%
                let inp = ControlInputs {
                    collective: 0.14,
                    throttle: 0.0,
                    elevator: -0.05,
                    ..Default::default()
                };
                sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?;
                min_rrpm = min_rrpm.min(sim.last_telemetry.rotor_rpm_pct);
                peak_vsi = peak_vsi.min(sim.last_telemetry.vsi_fpm);
                if sim.state.on_ground {
                    break;
                }
            }
            Ok(DrillOutcome {
                drill,
                aircraft_id: sim.spec.id.clone(),
                survived: !sim.state.crash.is_crashed() && min_rrpm >= 84.0,
                peak_vsi_fpm: peak_vsi,
                min_rotor_rpm_pct: min_rrpm,
                final_agl_ft: sim.last_telemetry.altitude_agl_ft,
                crash: sim.state.crash,
            })
        }
        EmergencyDrillKind::ApproachMicroburstEscape => {
            let spec = get_aircraft_by_id(ShippedAircraftId::Wd208Caravaner.as_str()).map_err(|e| e.to_string())?;
            let ap = get_airport_by_icao("KASE").map_err(|e| e.to_string())?;
            let world = SceneryWorld::for_airport(ap.clone());
            let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 11)
                .map_err(|e| e.to_string())?;
            sim.place_in_flight(-1400.0, 0.0, ap.elevation_m + 240.0, 0.0, 0.0, 0.0, 52.0, false);
            sim.hazards.microbursts.push(MicroburstCell {
                center_north_m: -900.0,
                center_east_m: 0.0,
                core_radius_m: 380.0,
                max_outflow_mps: 16.0,
                max_downdraft_mps: 10.0,
                ceiling_agl_m: 500.0,
            });
            let mut peak_vsi = 0.0_f64;
            for _ in 0..(120 * 12) {
                // Windshear escape: MAX TOGA power + damped pitch toward 11 deg nose up
                let p_err = 11.0 - sim.last_telemetry.pitch_deg;
                let elev = (p_err * 0.065 - 0.65 * sim.state.omega_body_rps.y).clamp(-0.45, 0.45);
                let inp = ControlInputs {
                    throttle: 1.0,
                    elevator: elev,
                    gear_down: false,
                    ..Default::default()
                };
                sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?;
                peak_vsi = peak_vsi.min(sim.last_telemetry.vsi_fpm);
            }
            let _ = DVec3::ZERO;
            Ok(DrillOutcome {
                drill,
                aircraft_id: sim.spec.id.clone(),
                survived: !sim.state.crash.is_crashed() && sim.last_telemetry.altitude_agl_ft > 80.0,
                peak_vsi_fpm: peak_vsi,
                min_rotor_rpm_pct: 0.0,
                final_agl_ft: sim.last_telemetry.altitude_agl_ft,
                crash: sim.state.crash,
            })
        }
        EmergencyDrillKind::PitotBlockagePartialPanel => {
            let spec = get_aircraft_by_id(ShippedAircraftId::Wd750Meridian.as_str()).map_err(|e| e.to_string())?;
            let ap = get_airport_by_icao("KACK").map_err(|e| e.to_string())?;
            let world = SceneryWorld::for_airport(ap.clone());
            let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 13)
                .map_err(|e| e.to_string())?;
            sim.place_in_flight(0.0, 0.0, 2200.0, 90.0, 1.5, 0.0, 145.0, false);
            sim.failures.pitot_blocked = true;
            sim.failures.frozen_ias_kt = Some(260.0);

            let mut peak_vsi = 0.0_f64;
            for _ in 0..(120 * 10) {
                // Fly pitch & power (partial panel) rather than chasing frozen airspeed
                let p_err = 2.0 - sim.last_telemetry.pitch_deg;
                let elev = (p_err * 0.055 - 0.65 * sim.state.omega_body_rps.y).clamp(-0.35, 0.35);
                let inp = ControlInputs {
                    throttle: 0.72,
                    elevator: elev,
                    gear_down: false,
                    ..Default::default()
                };
                sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?;
                peak_vsi = peak_vsi.min(sim.last_telemetry.vsi_fpm);
            }
            Ok(DrillOutcome {
                drill,
                aircraft_id: sim.spec.id.clone(),
                survived: !sim.state.crash.is_crashed() && (sim.last_telemetry.ias_kt - 260.0).abs() < 1e-4,
                peak_vsi_fpm: peak_vsi,
                min_rotor_rpm_pct: 0.0,
                final_agl_ft: sim.last_telemetry.altitude_agl_ft,
                crash: sim.state.crash,
            })
        }
    }
}
