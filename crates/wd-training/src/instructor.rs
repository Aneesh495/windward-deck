//! Live Certified Flight Instructor (CFI) real-time technique coach with prompt cooldowns.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_sim::{ControlInputs, SimTelemetry};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CoachPriority {
    TechniqueTip,
    SafetyCorrection,
    CriticalRecovery,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CfiPrompt {
    pub code: String,
    pub priority: CoachPriority,
    pub message: String,
    pub sim_time_s: f64,
}

#[derive(Debug, Clone, Default)]
pub struct CfiCoach {
    pub history: Vec<CfiPrompt>,
    last_prompt_time_s: f64,
    last_code: String,
}

impl CfiCoach {
    pub fn evaluate_tick(
        &mut self,
        spec: &AircraftSpec,
        tel: &SimTelemetry,
        inputs: &ControlInputs,
    ) -> Option<&CfiPrompt> {
        // Minimum 3.5s spacing between identical prompts to prevent chatter
        if tel.sim_time_s - self.last_prompt_time_s < 3.5 {
            return None;
        }

        let candidate = if tel.vrs_warning {
            Some((
                "CFI_VRS_EXIT",
                CoachPriority::CriticalRecovery,
                "Vortex Ring State detected! Lower collective slightly and push forward cyclic for airspeed >= 30 kt.",
            ))
        } else if tel.low_rotor_rpm_warning {
            Some((
                "CFI_LOW_RRPM",
                CoachPriority::CriticalRecovery,
                "Low rotor RPM! Lower collective immediately to preserve blade inertia.",
            ))
        } else if tel.stall_warning && !tel.on_ground {
            Some((
                "CFI_STALL_REC",
                CoachPriority::CriticalRecovery,
                "Stall angle reached! Release backpressure to lower nose and add climb power.",
            ))
        } else if !tel.on_ground && tel.roll_deg.abs() > 48.0 {
            Some((
                "CFI_OVERBANK",
                CoachPriority::SafetyCorrection,
                "Excessive bank angle! Level wings gently toward horizon.",
            ))
        } else if !tel.on_ground && tel.beta_deg.abs() > 8.5 {
            let msg = if tel.beta_deg > 0.0 {
                "Slipping right: add right rudder to center the slip/skid ball."
            } else {
                "Slipping left: add left rudder to center the slip/skid ball."
            };
            Some(("CFI_COORD", CoachPriority::TechniqueTip, msg))
        } else if !tel.on_ground
            && !spec.family.is_rotorcraft()
            && tel.altitude_agl_ft < 350.0
            && tel.vsi_fpm < -950.0
        {
            Some((
                "CFI_SINK_APPROACH",
                CoachPriority::SafetyCorrection,
                "High sink rate close to runway! Add pitch/power to stabilize below 750 fpm.",
            ))
        } else if tel.on_ground && tel.ground_speed_kt > 45.0 && (inputs.brake_left > 0.6 || inputs.brake_right > 0.6) {
            Some((
                "CFI_HIGH_SPEED_BRAKE",
                CoachPriority::TechniqueTip,
                "Heavy braking above 45 kt risks brake fade; hold slight aft stick after touchdown.",
            ))
        } else {
            None
        };

        if let Some((code, prio, msg)) = candidate {
            if code == self.last_code && tel.sim_time_s - self.last_prompt_time_s < 8.0 {
                return None;
            }
            self.last_prompt_time_s = tel.sim_time_s;
            self.last_code = code.to_string();
            self.history.push(CfiPrompt {
                code: code.into(),
                priority: prio,
                message: msg.into(),
                sim_time_s: tel.sim_time_s,
            });
            self.history.last()
        } else {
            None
        }
    }
}
