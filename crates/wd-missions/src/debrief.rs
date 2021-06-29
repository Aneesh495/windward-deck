//! Real-time flight envelope debriefing and stabilized approach grader.

use crate::runner::MissionOutcome;
use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_sim::SimTelemetry;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightDebrief {
    pub mission_id: String,
    pub aircraft_id: String,
    pub overall_grade: String,
    pub stabilized_at_500ft: bool,
    pub stabilized_at_200ft: bool,
    pub max_bank_deg: f64,
    pub max_pitch_deg: f64,
    pub max_load_factor_g: f64,
    pub min_load_factor_g: f64,
    pub stall_warning_seconds: f64,
    pub vrs_warning_seconds: f64,
    pub touchdown_sink_mps: f64,
    pub fuel_burned_kg: f64,
    pub summary_notes: Vec<String>,
}

pub struct FlightDebriefTracker {
    max_bank_deg: f64,
    max_pitch_deg: f64,
    max_g: f64,
    min_g: f64,
    stall_warn_s: f64,
    vrs_warn_s: f64,
    initial_fuel_kg: Option<f64>,
    last_fuel_kg: f64,
    stabilized_500: bool,
    stabilized_200: bool,
}

impl Default for FlightDebriefTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl FlightDebriefTracker {
    pub fn new() -> Self {
        Self {
            max_bank_deg: 0.0,
            max_pitch_deg: 0.0,
            max_g: 1.0,
            min_g: 1.0,
            stall_warn_s: 0.0,
            vrs_warn_s: 0.0,
            initial_fuel_kg: None,
            last_fuel_kg: 0.0,
            stabilized_500: true,
            stabilized_200: true,
        }
    }

    pub fn observe(&mut self, tel: &SimTelemetry, dt: f64) {
        if self.initial_fuel_kg.is_none() {
            self.initial_fuel_kg = Some(tel.fuel_remaining_kg);
        }
        self.last_fuel_kg = tel.fuel_remaining_kg;
        self.max_bank_deg = self.max_bank_deg.max(tel.roll_deg.abs());
        self.max_pitch_deg = self.max_pitch_deg.max(tel.pitch_deg.abs());
        self.max_g = self.max_g.max(tel.load_factor_g);
        self.min_g = self.min_g.min(tel.load_factor_g);
        if tel.stall_warning {
            self.stall_warn_s += dt;
        }
        if tel.vrs_warning {
            self.vrs_warn_s += dt;
        }
        if !tel.on_ground && tel.vsi_fpm < -100.0 {
            if (450.0..=550.0).contains(&tel.altitude_agl_ft)
                && (tel.roll_deg.abs() > 20.0 || tel.vsi_fpm < -1300.0)
            {
                self.stabilized_500 = false;
            }
            if (175.0..=225.0).contains(&tel.altitude_agl_ft)
                && (tel.roll_deg.abs() > 12.0 || tel.vsi_fpm < -1100.0)
            {
                self.stabilized_200 = false;
            }
        }
    }

    pub fn finalize(&self, spec: &AircraftSpec, outcome: &MissionOutcome) -> FlightDebrief {
        let fuel_burned = self
            .initial_fuel_kg
            .map(|f0| (f0 - self.last_fuel_kg).max(0.0))
            .unwrap_or(0.0);
        let mut notes = Vec::new();
        if outcome.passed && outcome.max_touchdown_sink_mps <= 1.8 {
            notes.push("Smooth touchdown within optimal vertical speed limits.".into());
        }
        if self.stall_warn_s > 1.0 {
            notes.push(format!("Stall warning triggered for {:.1}s.", self.stall_warn_s));
        }
        if self.vrs_warn_s > 0.5 {
            notes.push(format!("Vortex Ring State entered for {:.1}s.", self.vrs_warn_s));
        }
        if self.max_g > spec.limits.max_g_pos {
            notes.push("Peak positive load factor exceeded normal operating envelope.".into());
        }
        if notes.is_empty() {
            notes.push("Clean flight discipline maintained across all mission phases.".into());
        }

        let grade = if !outcome.passed {
            "INCOMPLETE"
        } else if outcome.score >= 92 && self.stall_warn_s < 0.5 && self.stabilized_200 {
            "A+"
        } else if outcome.score >= 82 {
            "A"
        } else {
            "B"
        };

        FlightDebrief {
            mission_id: outcome.mission_id.clone(),
            aircraft_id: outcome.aircraft_id.clone(),
            overall_grade: grade.into(),
            stabilized_at_500ft: self.stabilized_500,
            stabilized_at_200ft: self.stabilized_200,
            max_bank_deg: self.max_bank_deg,
            max_pitch_deg: self.max_pitch_deg,
            max_load_factor_g: self.max_g,
            min_load_factor_g: self.min_g,
            stall_warning_seconds: self.stall_warn_s,
            vrs_warning_seconds: self.vrs_warn_s,
            touchdown_sink_mps: outcome.max_touchdown_sink_mps,
            fuel_burned_kg: fuel_burned,
            summary_notes: notes,
        }
    }
}
