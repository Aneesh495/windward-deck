//! Automatic post-flight phase segmentation (Taxi, Takeoff, Climb, Cruise, Approach, Landing).

use crate::fdr::FdrSample;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlightPhase {
    Parked,
    Taxi,
    TakeoffClimb,
    Cruise,
    DescentApproach,
    LandingRoll,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightPhaseSummary {
    pub total_duration_s: f64,
    pub max_alt_msl_ft: f64,
    pub max_tas_kt: f64,
    pub max_load_factor_g: f64,
    pub min_load_factor_g: f64,
    pub total_fuel_burned_kg: f64,
    pub climb_seconds: f64,
    pub cruise_seconds: f64,
    pub approach_seconds: f64,
}

pub fn classify_sample_phase(s: &FdrSample) -> FlightPhase {
    if s.on_ground {
        if s.gs_kt < 2.0 {
            FlightPhase::Parked
        } else if s.gs_kt > 32.0 {
            FlightPhase::LandingRoll
        } else {
            FlightPhase::Taxi
        }
    } else if s.vsi_fpm > 250.0 {
        FlightPhase::TakeoffClimb
    } else if s.vsi_fpm < -250.0 {
        FlightPhase::DescentApproach
    } else {
        FlightPhase::Cruise
    }
}

pub fn summarize_fdr(samples: &[FdrSample]) -> FlightPhaseSummary {
    if samples.is_empty() {
        return FlightPhaseSummary {
            total_duration_s: 0.0,
            max_alt_msl_ft: 0.0,
            max_tas_kt: 0.0,
            max_load_factor_g: 1.0,
            min_load_factor_g: 1.0,
            total_fuel_burned_kg: 0.0,
            climb_seconds: 0.0,
            cruise_seconds: 0.0,
            approach_seconds: 0.0,
        };
    }

    let mut max_alt = f64::MIN;
    let mut max_tas = 0.0_f64;
    let mut max_g = f64::MIN;
    let mut min_g = f64::MAX;
    let mut climb_s = 0.0;
    let mut cruise_s = 0.0;
    let mut app_s = 0.0;

    for i in 0..samples.len() {
        let s = &samples[i];
        let dt = if i + 1 < samples.len() {
            (samples[i + 1].sim_time_s - s.sim_time_s).max(0.0)
        } else {
            0.0
        };
        max_alt = max_alt.max(s.alt_msl_ft);
        max_tas = max_tas.max(s.tas_kt);
        max_g = max_g.max(s.load_factor_g);
        min_g = min_g.min(s.load_factor_g);
        match classify_sample_phase(s) {
            FlightPhase::TakeoffClimb => climb_s += dt,
            FlightPhase::Cruise => cruise_s += dt,
            FlightPhase::DescentApproach => app_s += dt,
            _ => {}
        }
    }

    let first = &samples[0];
    let last = samples.last().unwrap();
    FlightPhaseSummary {
        total_duration_s: (last.sim_time_s - first.sim_time_s).max(0.0),
        max_alt_msl_ft: max_alt,
        max_tas_kt: max_tas,
        max_load_factor_g: max_g,
        min_load_factor_g: min_g,
        total_fuel_burned_kg: (first.fuel_kg - last.fuel_kg).max(0.0),
        climb_seconds: climb_s,
        cruise_seconds: cruise_s,
        approach_seconds: app_s,
    }
}
