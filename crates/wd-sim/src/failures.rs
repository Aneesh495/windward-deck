//! Emergency failure injection and degraded system semantics for flight training.

use serde::{Deserialize, Serialize};
use crate::state::ControlInputs;

/// Active failure modes that can be injected for emergency training and recovery checks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct FailureState {
    pub engine_failed: bool,
    pub alternator_failed: bool,
    pub pitot_blocked: bool,
    pub fuel_leak_kgps: f64,
    pub rotor_governor_failed: bool,
    pub sas_failed: bool,
    pub frozen_ias_kt: Option<f64>,
}

impl FailureState {
    pub fn clear_all(&mut self) {
        *self = Self::default();
    }

    pub fn active_count(&self) -> usize {
        [
            self.engine_failed,
            self.alternator_failed,
            self.pitot_blocked,
            self.fuel_leak_kgps > 0.0,
            self.rotor_governor_failed,
            self.sas_failed,
        ]
        .into_iter()
        .filter(|&b| b)
        .count()
    }

    /// Applies active failure overrides to pilot control inputs before stepping the fixed-delta simulator.
    pub fn apply_to_inputs(&self, inputs: &mut ControlInputs) {
        if self.engine_failed {
            inputs.engine_running_cmd = false;
            inputs.throttle = 0.0;
        }
        if self.rotor_governor_failed {
            inputs.rotor_governor = false;
        }
    }
}
