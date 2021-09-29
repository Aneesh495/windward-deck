//! Smooth electric pitch/roll/rudder trim wheel integrators, flap notch detent state machine,
//! and rate-limited surface smoothing filter.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_sim::ControlInputs;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CockpitInputConditioner {
    pub trim_rate_per_s: f64,
    pub pitch_trim: f64,
    pub roll_trim: f64,
    pub yaw_trim: f64,
    pub flap_detent_index: usize,
    pub smoothed_aileron: f64,
    pub smoothed_elevator: f64,
    pub smoothed_rudder: f64,
}

impl Default for CockpitInputConditioner {
    fn default() -> Self {
        Self {
            trim_rate_per_s: 0.16,
            pitch_trim: 0.0,
            roll_trim: 0.0,
            yaw_trim: 0.0,
            flap_detent_index: 0,
            smoothed_aileron: 0.0,
            smoothed_elevator: 0.0,
            smoothed_rudder: 0.0,
        }
    }
}

impl CockpitInputConditioner {
    pub fn step_flap_up(&mut self) {
        self.flap_detent_index = self.flap_detent_index.saturating_sub(1);
    }

    pub fn step_flap_down(&mut self, spec: &AircraftSpec) {
        let max_idx = spec.aero.flap_detents_deg.len().saturating_sub(1);
        if self.flap_detent_index < max_idx {
            self.flap_detent_index += 1;
        }
    }

    pub fn target_flap_normalized(&self, spec: &AircraftSpec) -> f64 {
        let count = spec.aero.flap_detents_deg.len();
        if count <= 1 {
            return 0.0;
        }
        (self.flap_detent_index as f64 / (count - 1) as f64).clamp(0.0, 1.0)
    }

    /// Applies trim rates, rate-limits sudden stick spikes, and writes flap detent to `inputs`.
    pub fn apply(
        &mut self,
        spec: &AircraftSpec,
        trim_pitch_cmd: f64,
        trim_roll_cmd: f64,
        trim_yaw_cmd: f64,
        dt: f64,
        inputs: &mut ControlInputs,
    ) {
        self.pitch_trim = (self.pitch_trim + trim_pitch_cmd * self.trim_rate_per_s * dt).clamp(-0.6, 0.6);
        self.roll_trim = (self.roll_trim + trim_roll_cmd * self.trim_rate_per_s * dt).clamp(-0.4, 0.4);
        self.yaw_trim = (self.yaw_trim + trim_yaw_cmd * self.trim_rate_per_s * dt).clamp(-0.4, 0.4);

        let max_step = (4.8 * dt).clamp(0.02, 1.0);
        self.smoothed_aileron += (inputs.aileron - self.smoothed_aileron).clamp(-max_step, max_step);
        self.smoothed_elevator += (inputs.elevator - self.smoothed_elevator).clamp(-max_step, max_step);
        self.smoothed_rudder += (inputs.rudder - self.smoothed_rudder).clamp(-max_step, max_step);

        inputs.aileron = self.smoothed_aileron;
        inputs.elevator = self.smoothed_elevator;
        inputs.rudder = self.smoothed_rudder;
        inputs.trim_pitch = self.pitch_trim;
        inputs.trim_roll = self.roll_trim;
        inputs.trim_yaw = self.yaw_trim;
        inputs.flaps = self.target_flap_normalized(spec);
    }
}
