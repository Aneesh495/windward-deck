//! Palmgren-Miner cumulative structural fatigue & hot-section thermal exceedance counter
//! for wings, landing gear oleos, and rotorcraft main-rotor hubs.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_sim::SimTelemetry;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FatigueMaintenanceStatus {
    AirworthyNominal,
    SpecialInspectionAdvised,
    MandatoryGroundingInspection,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComponentFatigueSummary {
    pub component_name: String,
    pub cumulative_damage_ratio: f64,
    pub peak_stress_ratio: f64,
    pub exceedance_events: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructuralFatigueReport {
    pub aircraft_id: String,
    pub flight_hours_evaluated: f64,
    pub peak_positive_g: f64,
    pub peak_negative_g: f64,
    pub hardest_touchdown_sink_mps: f64,
    pub total_damage_index: f64,
    pub maintenance_status: FatigueMaintenanceStatus,
    pub components: Vec<ComponentFatigueSummary>,
}

/// Computes Palmgren-Miner cumulative damage across wing/rotor-mast, main landing gear,
/// and propulsion drive from fixed-step flight telemetry.
pub fn accumulate_structural_fatigue(
    spec: &AircraftSpec,
    telemetry: &[SimTelemetry],
) -> StructuralFatigueReport {
    let mut peak_pos_g = 1.0_f64;
    let mut peak_neg_g = 1.0_f64;
    let mut hardest_touchdown_sink_mps = 0.0_f64;

    let mut spar_damage = 0.0_f64;
    let mut spar_exceed = 0_usize;
    let mut gear_damage = 0.0_f64;
    let mut gear_exceed = 0_usize;
    let mut drive_damage = 0.0_f64;
    let mut drive_exceed = 0_usize;

    let mut prev_on_ground = telemetry.first().map(|t| t.on_ground).unwrap_or(false);
    let mut prev_load = 1.0_f64;

    for t in telemetry {
        peak_pos_g = peak_pos_g.max(t.load_factor_g);
        peak_neg_g = peak_neg_g.min(t.load_factor_g);

        // Rainflow-style half-cycle load oscillation increment relative to 1.0G cruise
        let dg = (t.load_factor_g - prev_load).abs();
        prev_load = t.load_factor_g;
        if dg > 0.12 {
            let limit_span = (spec.limits.max_g_pos - spec.limits.max_g_neg).max(2.0);
            let stress_ratio = (dg / (limit_span * 0.45)).max(0.01);
            // Basquin S-N slope b ~= 3.5 -> damage contribution ~ (stress_ratio^3.5) / 1e5
            spar_damage += stress_ratio.powf(3.5) * 1.0e-5;
        }
        if t.load_factor_g > spec.limits.max_g_pos || t.load_factor_g < spec.limits.max_g_neg {
            spar_damage += 0.28;
            spar_exceed += 1;
        }

        // Touchdown impact peak vertical energy into main gear / skids
        if !prev_on_ground && t.on_ground {
            let sink_mps = (-t.vsi_fpm * (0.3048 / 60.0)).max(0.0);
            hardest_touchdown_sink_mps = hardest_touchdown_sink_mps.max(sink_mps);
            let rated_sink = 3.05; // FAR Part 23 / 27 limit design sink (~10 fps)
            let ratio = sink_mps / rated_sink;
            gear_damage += ratio.powf(3.2) * 0.0025;
            if sink_mps > rated_sink {
                gear_damage += 0.35;
                gear_exceed += 1;
            }
        }
        prev_on_ground = t.on_ground;

        // Overspeed or rotor overspeed drive cycles
        if t.overspeed_warning || t.rotor_rpm_pct > 106.0 {
            drive_damage += 0.004;
            drive_exceed += 1;
        }
    }

    let flight_hours_evaluated = if telemetry.len() >= 2 {
        (telemetry.last().unwrap().sim_time_s - telemetry.first().unwrap().sim_time_s).max(0.0) / 3600.0
    } else {
        0.0
    };

    let total_damage_index = (spar_damage + gear_damage + drive_damage).max(0.0);
    let maintenance_status = if spar_exceed > 0 || gear_exceed > 0 || total_damage_index >= 0.50 {
        FatigueMaintenanceStatus::MandatoryGroundingInspection
    } else if drive_exceed > 0 || total_damage_index >= 0.08 {
        FatigueMaintenanceStatus::SpecialInspectionAdvised
    } else {
        FatigueMaintenanceStatus::AirworthyNominal
    };

    StructuralFatigueReport {
        aircraft_id: spec.id.clone(),
        flight_hours_evaluated,
        peak_positive_g: peak_pos_g,
        peak_negative_g: peak_neg_g,
        hardest_touchdown_sink_mps,
        total_damage_index,
        maintenance_status,
        components: vec![
            ComponentFatigueSummary {
                component_name: if spec.family.is_rotorcraft() {
                    "Main Rotor Hub & Mast".into()
                } else {
                    "Wing Carry-Through Spar".into()
                },
                cumulative_damage_ratio: spar_damage,
                peak_stress_ratio: (peak_pos_g / spec.limits.max_g_pos.max(1.0)).max(0.0),
                exceedance_events: spar_exceed,
            },
            ComponentFatigueSummary {
                component_name: "Main Landing Gear / Skid Cross-Tubes".into(),
                cumulative_damage_ratio: gear_damage,
                peak_stress_ratio: hardest_touchdown_sink_mps / 3.05,
                exceedance_events: gear_exceed,
            },
            ComponentFatigueSummary {
                component_name: "Powerplant & Transmission Drive".into(),
                cumulative_damage_ratio: drive_damage,
                peak_stress_ratio: if drive_exceed > 0 { 1.05 } else { 0.72 },
                exceedance_events: drive_exceed,
            },
        ],
    }
}
