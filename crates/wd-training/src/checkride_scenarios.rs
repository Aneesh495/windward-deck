//! FAA ACS-aligned Practical Checkride Maneuver Grader evaluating steep turns,
//! slow flight, precision hover turns, and stabilized short-field approaches.

use serde::{Deserialize, Serialize};
use wd_sim::SimTelemetry;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CheckrideManeuverKind {
    SteepTurn45Deg,
    SlowFlightCleanConfig,
    HelicopterPedalHoverTurn360,
    ShortFieldApproachAndFlare,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AcsToleranceSpec {
    pub bank_target_deg: Option<f64>,
    pub bank_tol_deg: f64,
    pub alt_tol_ft: f64,
    pub airspeed_tol_kt: f64,
    pub roll_out_heading_tol_deg: f64,
    pub max_touchdown_sink_fpm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CheckrideManeuverGrade {
    pub maneuver: CheckrideManeuverKind,
    pub sample_count: usize,
    pub passed: bool,
    pub score_0_to_100: u32,
    pub max_alt_deviation_ft: f64,
    pub max_airspeed_deviation_kt: f64,
    pub max_bank_error_deg: f64,
    pub rollout_heading_error_deg: f64,
    pub exceeded_criteria: Vec<String>,
}

pub fn acs_standards_for(kind: CheckrideManeuverKind) -> AcsToleranceSpec {
    match kind {
        CheckrideManeuverKind::SteepTurn45Deg => AcsToleranceSpec {
            bank_target_deg: Some(45.0),
            bank_tol_deg: 5.0,
            alt_tol_ft: 100.0,
            airspeed_tol_kt: 10.0,
            roll_out_heading_tol_deg: 10.0,
            max_touchdown_sink_fpm: None,
        },
        CheckrideManeuverKind::SlowFlightCleanConfig => AcsToleranceSpec {
            bank_target_deg: None,
            bank_tol_deg: 10.0,
            alt_tol_ft: 100.0,
            airspeed_tol_kt: 10.0,
            roll_out_heading_tol_deg: 10.0,
            max_touchdown_sink_fpm: None,
        },
        CheckrideManeuverKind::HelicopterPedalHoverTurn360 => AcsToleranceSpec {
            bank_target_deg: Some(0.0),
            bank_tol_deg: 8.0,
            alt_tol_ft: 15.0,
            airspeed_tol_kt: 8.0,
            roll_out_heading_tol_deg: 10.0,
            max_touchdown_sink_fpm: None,
        },
        CheckrideManeuverKind::ShortFieldApproachAndFlare => AcsToleranceSpec {
            bank_target_deg: Some(0.0),
            bank_tol_deg: 12.0,
            alt_tol_ft: 150.0,
            airspeed_tol_kt: 10.0,
            roll_out_heading_tol_deg: 8.0,
            max_touchdown_sink_fpm: Some(450.0),
        },
    }
}

/// Grades a telemetry window captured during a checkride maneuver against ACS tolerances.
pub fn grade_checkride_maneuver(
    kind: CheckrideManeuverKind,
    target_alt_ft: f64,
    target_ias_kt: f64,
    target_rollout_hdg_deg: f64,
    samples: &[SimTelemetry],
) -> CheckrideManeuverGrade {
    let spec = acs_standards_for(kind);
    if samples.is_empty() {
        return CheckrideManeuverGrade {
            maneuver: kind,
            sample_count: 0,
            passed: false,
            score_0_to_100: 0,
            max_alt_deviation_ft: 0.0,
            max_airspeed_deviation_kt: 0.0,
            max_bank_error_deg: 0.0,
            rollout_heading_error_deg: 0.0,
            exceeded_criteria: vec!["No telemetry samples recorded during maneuver.".into()],
        };
    }

    let mut max_alt_dev = 0.0_f64;
    let mut max_ias_dev = 0.0_f64;
    let mut max_bank_err = 0.0_f64;
    let mut max_td_sink = 0.0_f64;
    let mut prev_airborne = !samples[0].on_ground;

    for (idx, t) in samples.iter().enumerate() {
        let alt_ref = if kind == CheckrideManeuverKind::HelicopterPedalHoverTurn360 {
            t.altitude_agl_ft
        } else {
            t.altitude_msl_ft
        };
        if kind != CheckrideManeuverKind::ShortFieldApproachAndFlare {
            max_alt_dev = max_alt_dev.max((alt_ref - target_alt_ft).abs());
        }
        max_ias_dev = max_ias_dev.max((t.ias_kt - target_ias_kt).abs());

        if let Some(target_bank) = spec.bank_target_deg {
            // Skip initial 15% entry roll-in and final 15% rollout when grading steep turns
            let in_turn_core = kind != CheckrideManeuverKind::SteepTurn45Deg
                || (idx * 10 >= samples.len() * 2 && idx * 10 <= samples.len() * 8);
            if in_turn_core {
                let err = (t.roll_deg.abs() - target_bank.abs()).abs();
                max_bank_err = max_bank_err.max(err);
            }
        }
        if prev_airborne && t.on_ground {
            max_td_sink = max_td_sink.max((-t.vsi_fpm).max(0.0));
        }
        prev_airborne = !t.on_ground;
    }

    let last = samples.last().unwrap();
    let rollout_err = ((target_rollout_hdg_deg - last.heading_true_deg + 540.0).rem_euclid(360.0) - 180.0).abs();

    let mut exceeded = Vec::new();
    if kind != CheckrideManeuverKind::ShortFieldApproachAndFlare && max_alt_dev > spec.alt_tol_ft {
        exceeded.push(format!("Altitude excursion {:.1} ft > {:.0} ft", max_alt_dev, spec.alt_tol_ft));
    }
    if max_ias_dev > spec.airspeed_tol_kt {
        exceeded.push(format!("Airspeed deviation {:.1} kt > {:.0} kt", max_ias_dev, spec.airspeed_tol_kt));
    }
    if max_bank_err > spec.bank_tol_deg {
        exceeded.push(format!("Bank error {:.1} deg > {:.0} deg", max_bank_err, spec.bank_tol_deg));
    }
    if rollout_err > spec.roll_out_heading_tol_deg {
        exceeded.push(format!(
            "Rollout heading error {:.1} deg > {:.0} deg",
            rollout_err, spec.roll_out_heading_tol_deg
        ));
    }
    if let Some(sink_lim) = spec.max_touchdown_sink_fpm {
        if max_td_sink > sink_lim {
            exceeded.push(format!("Touchdown sink {:.0} fpm > {:.0} fpm", max_td_sink, sink_lim));
        }
    }

    let passed = exceeded.is_empty();
    let penalty = (exceeded.len() as u32) * 18
        + ((max_alt_dev / spec.alt_tol_ft).min(1.0) * 6.0) as u32
        + ((max_ias_dev / spec.airspeed_tol_kt).min(1.0) * 6.0) as u32;
    let score = 100u32.saturating_sub(penalty);

    CheckrideManeuverGrade {
        maneuver: kind,
        sample_count: samples.len(),
        passed,
        score_0_to_100: score,
        max_alt_deviation_ft: max_alt_dev,
        max_airspeed_deviation_kt: max_ias_dev,
        max_bank_error_deg: max_bank_err,
        rollout_heading_error_deg: rollout_err,
        exceeded_criteria: exceeded,
    }
}
