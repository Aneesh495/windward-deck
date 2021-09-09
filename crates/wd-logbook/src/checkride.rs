//! Automated FAA Airman Certification Standards (ACS) Practical Checkride Examiner.

use serde::{Deserialize, Serialize};
use wd_sim::SimTelemetry;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CheckrideManeuver {
    SteepTurn45Deg,
    StabilizedFinalApproach,
    RotorcraftHoverStationKeeping,
    GliderSteadyBestGlide,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AcsToleranceSpec {
    pub maneuver: CheckrideManeuver,
    pub target_altitude_ft: f64,
    pub alt_tolerance_ft: f64,
    pub target_airspeed_kt: f64,
    pub speed_tolerance_kt: f64,
    pub target_bank_deg: Option<f64>,
    pub bank_tolerance_deg: f64,
    pub max_sink_mps: f64,
}

impl AcsToleranceSpec {
    pub fn private_steep_turn(alt_ft: f64, ias_kt: f64) -> Self {
        Self {
            maneuver: CheckrideManeuver::SteepTurn45Deg,
            target_altitude_ft: alt_ft,
            alt_tolerance_ft: 100.0,
            target_airspeed_kt: ias_kt,
            speed_tolerance_kt: 10.0,
            target_bank_deg: Some(45.0),
            bank_tolerance_deg: 5.0,
            max_sink_mps: 2.0,
        }
    }

    pub fn rotor_hover(alt_agl_ft: f64) -> Self {
        Self {
            maneuver: CheckrideManeuver::RotorcraftHoverStationKeeping,
            target_altitude_ft: alt_agl_ft,
            alt_tolerance_ft: 15.0,
            target_airspeed_kt: 0.0,
            speed_tolerance_kt: 8.0,
            target_bank_deg: None,
            bank_tolerance_deg: 10.0,
            max_sink_mps: 1.5,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CheckrideReport {
    pub maneuver: CheckrideManeuver,
    pub sample_count: usize,
    pub max_alt_deviation_ft: f64,
    pub max_speed_deviation_kt: f64,
    pub max_bank_deviation_deg: f64,
    pub in_tolerance_fraction: f64,
    pub passed: bool,
    pub examiner_notes: String,
}

pub struct CheckrideExaminer {
    pub spec: AcsToleranceSpec,
    samples: usize,
    in_tol: usize,
    max_alt_err: f64,
    max_spd_err: f64,
    max_bank_err: f64,
}

impl CheckrideExaminer {
    pub fn new(spec: AcsToleranceSpec) -> Self {
        Self {
            spec,
            samples: 0,
            in_tol: 0,
            max_alt_err: 0.0,
            max_spd_err: 0.0,
            max_bank_err: 0.0,
        }
    }

    pub fn observe(&mut self, tel: &SimTelemetry) {
        self.samples += 1;
        let alt_val = if self.spec.maneuver == CheckrideManeuver::RotorcraftHoverStationKeeping {
            tel.altitude_agl_ft
        } else {
            tel.altitude_msl_ft
        };
        let alt_err = (alt_val - self.spec.target_altitude_ft).abs();
        let spd_err = if self.spec.maneuver == CheckrideManeuver::RotorcraftHoverStationKeeping {
            tel.ground_speed_kt
        } else {
            (tel.ias_kt - self.spec.target_airspeed_kt).abs()
        };
        let bank_err = match self.spec.target_bank_deg {
            Some(tb) => (tel.roll_deg.abs() - tb).abs(),
            None => tel.roll_deg.abs(),
        };

        self.max_alt_err = self.max_alt_err.max(alt_err);
        self.max_spd_err = self.max_spd_err.max(spd_err);
        self.max_bank_err = self.max_bank_err.max(bank_err);

        if alt_err <= self.spec.alt_tolerance_ft
            && spd_err <= self.spec.speed_tolerance_kt
            && bank_err <= self.spec.bank_tolerance_deg
        {
            self.in_tol += 1;
        }
    }

    pub fn finalize(&self) -> CheckrideReport {
        let frac = if self.samples > 0 {
            self.in_tol as f64 / self.samples as f64
        } else {
            0.0
        };
        let passed = self.samples >= 60 && frac >= 0.85;
        CheckrideReport {
            maneuver: self.spec.maneuver,
            sample_count: self.samples,
            max_alt_deviation_ft: self.max_alt_err,
            max_speed_deviation_kt: self.max_spd_err,
            max_bank_deviation_deg: self.max_bank_err,
            in_tolerance_fraction: frac,
            passed,
            examiner_notes: if passed {
                "Meets FAA ACS tolerances across maneuver window.".into()
            } else {
                format!(
                    "Exceeded ACS bounds: {:.1}% within tolerances (max alt dev {:.0}ft, spd {:.1}kt).",
                    frac * 100.0,
                    self.max_alt_err,
                    self.max_spd_err
                )
            },
        }
    }
}
