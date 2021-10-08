//! Compares shipped Windward Deck fleet polars & rotor envelopes against Type Certificate POH targets.

use crate::polar_extractor::extract_fixed_wing_polar;
use crate::rotor_sweep::sweep_rotorcraft_envelope;
use serde::{Deserialize, Serialize};
use wd_aircraft::{all_aircraft, AircraftFamily};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FleetCalibrationCheck {
    pub aircraft_id: String,
    pub metric_name: String,
    pub target_value: f64,
    pub observed_value: f64,
    pub rel_error_pct: f64,
    pub passed: bool,
}

pub fn run_fleet_poh_calibration() -> Vec<FleetCalibrationCheck> {
    let mut checks = Vec::new();
    for spec in all_aircraft() {
        let m = spec.mass.max_takeoff_mass_kg * 0.92;
        if spec.family.is_rotorcraft() {
            if let Some(rw) = sweep_rotorcraft_envelope(&spec, m) {
                let target_ceil = if spec.family == AircraftFamily::UtilityRotorcraft {
                    12_000.0
                } else {
                    8_000.0
                };
                checks.push(FleetCalibrationCheck {
                    aircraft_id: spec.id.clone(),
                    metric_name: "IGE Hover Ceiling >= target (ft)".into(),
                    target_value: target_ceil,
                    observed_value: rw.max_ige_ceiling_ft,
                    rel_error_pct: 0.0,
                    passed: rw.max_ige_ceiling_ft >= target_ceil,
                });
                checks.push(FleetCalibrationCheck {
                    aircraft_id: spec.id.clone(),
                    metric_name: "Autorotation Min Sink <= 2200 fpm".into(),
                    target_value: 2200.0,
                    observed_value: rw.min_sink_fpm,
                    rel_error_pct: 0.0,
                    passed: rw.min_sink_fpm <= 2200.0 && rw.min_sink_fpm >= 600.0,
                });
            }
        } else {
            let fw = extract_fixed_wing_polar(&spec, m);
            let min_ld = match spec.family {
                AircraftFamily::Glider => 30.0,
                AircraftFamily::RegionalJet => 13.0,
                _ => 8.0,
            };
            checks.push(FleetCalibrationCheck {
                aircraft_id: spec.id.clone(),
                metric_name: "Best Clean L/D >= min".into(),
                target_value: min_ld,
                observed_value: fw.max_ld_clean,
                rel_error_pct: 0.0,
                passed: fw.max_ld_clean >= min_ld,
            });
            if spec.family != AircraftFamily::Glider {
                checks.push(FleetCalibrationCheck {
                    aircraft_id: spec.id.clone(),
                    metric_name: "Sea Level Peak ROC >= 550 fpm".into(),
                    target_value: 550.0,
                    observed_value: fw.peak_roc_fpm,
                    rel_error_pct: 0.0,
                    passed: fw.peak_roc_fpm >= 550.0,
                });
            }
        }
    }
    checks
}
