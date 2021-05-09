//! HOTAS/joystick calibration wizard and invalid controller disconnect detection & recovery.

use crate::binding::{AxisCurve, ControlAxis, ControlBindingProfile, ControlError};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use wd_sim::ControlInputs;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AxisCalibrationAccum {
    pub axis: ControlAxis,
    pub symmetric: bool,
    pub samples: Vec<f64>,
    pub center_samples: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationReport {
    pub profile_name: String,
    pub calibrated_axes: Vec<ControlAxis>,
    pub measured_jitter_by_axis: BTreeMap<ControlAxis, f64>,
    pub recommended_deadzone_by_axis: BTreeMap<ControlAxis, f64>,
    pub passed: bool,
    pub notes: Vec<String>,
}

/// Captures raw sweeps and center rest samples, checks range/noise, and updates `AxisCurve`s.
pub struct CalibrationWizard {
    accums: BTreeMap<ControlAxis, AxisCalibrationAccum>,
}

impl Default for CalibrationWizard {
    fn default() -> Self {
        Self::new()
    }
}

impl CalibrationWizard {
    pub fn new() -> Self {
        Self {
            accums: BTreeMap::new(),
        }
    }

    pub fn push_sweep_sample(&mut self, axis: ControlAxis, symmetric: bool, raw: f64) -> Result<(), ControlError> {
        if !raw.is_finite() {
            return Err(ControlError::CalibrationFailed(format!(
                "non-finite sample received on axis {:?}",
                axis
            )));
        }
        let entry = self.accums.entry(axis).or_insert_with(|| AxisCalibrationAccum {
            axis,
            symmetric,
            samples: Vec::new(),
            center_samples: Vec::new(),
        });
        entry.samples.push(raw);
        Ok(())
    }

    pub fn push_center_sample(&mut self, axis: ControlAxis, symmetric: bool, raw: f64) -> Result<(), ControlError> {
        if !raw.is_finite() {
            return Err(ControlError::CalibrationFailed(format!(
                "non-finite center sample on axis {:?}",
                axis
            )));
        }
        let entry = self.accums.entry(axis).or_insert_with(|| AxisCalibrationAccum {
            axis,
            symmetric,
            samples: Vec::new(),
            center_samples: Vec::new(),
        });
        entry.center_samples.push(raw);
        Ok(())
    }

    pub fn finalize(&self, profile: &mut ControlBindingProfile) -> Result<CalibrationReport, ControlError> {
        if self.accums.is_empty() {
            return Err(ControlError::CalibrationFailed(
                "no calibration samples captured".into(),
            ));
        }

        let mut next_axes = profile.axes.clone();
        let mut calibrated_axes = Vec::new();
        let mut jitter_map = BTreeMap::new();
        let mut deadzone_map = BTreeMap::new();
        let mut notes = Vec::new();

        for (&axis, acc) in &self.accums {
            if acc.samples.len() < 3 {
                return Err(ControlError::CalibrationFailed(format!(
                    "axis {:?} requires at least 3 sweep samples",
                    axis
                )));
            }
            let min_v = acc.samples.iter().copied().fold(f64::MAX, f64::min);
            let max_v = acc.samples.iter().copied().fold(f64::MIN, f64::max);
            let span = max_v - min_v;
            if span < 0.35 {
                return Err(ControlError::CalibrationFailed(format!(
                    "axis {:?} span {:.3} too narrow (stuck or disconnected axis)",
                    axis, span
                )));
            }
            let center_v = if acc.center_samples.is_empty() {
                0.5 * (min_v + max_v)
            } else {
                acc.center_samples.iter().sum::<f64>() / acc.center_samples.len() as f64
            };
            let jitter = if acc.center_samples.len() >= 2 {
                let cmin = acc.center_samples.iter().copied().fold(f64::MAX, f64::min);
                let cmax = acc.center_samples.iter().copied().fold(f64::MIN, f64::max);
                (cmax - cmin) / span
            } else {
                0.01
            };
            let rec_dz = (jitter * 1.8 + 0.02).clamp(0.02, 0.18);

            let prev = next_axes.get(&axis).copied().unwrap_or_else(|| {
                if acc.symmetric {
                    AxisCurve::symmetric_default()
                } else {
                    AxisCurve::unipolar_default()
                }
            });
            let updated = AxisCurve {
                raw_min: min_v,
                raw_center: center_v.clamp(min_v + 0.05, max_v - 0.05),
                raw_max: max_v,
                deadzone: rec_dz,
                symmetric: acc.symmetric,
                ..prev
            };
            updated.validate(axis)?;
            next_axes.insert(axis, updated);
            calibrated_axes.push(axis);
            jitter_map.insert(axis, jitter);
            deadzone_map.insert(axis, rec_dz);
            notes.push(format!(
                "{:?}: span=[{:.3}, {:.3}], center={:.3}, deadzone={:.3}",
                axis, min_v, max_v, center_v, rec_dz
            ));
        }

        // Only mutate profile after all axes validate cleanly
        profile.axes = next_axes;
        Ok(CalibrationReport {
            profile_name: profile.profile_name.clone(),
            calibrated_axes,
            measured_jitter_by_axis: jitter_map,
            recommended_deadzone_by_axis: deadzone_map,
            passed: true,
            notes,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControllerStatus {
    Connected,
    DisconnectedSafeHold,
    InvalidSignalHold,
    KeyboardFallbackOnly,
}

/// Monitors physical HOTAS/gamepad health and engages safe neutral-trim hold on disconnect or invalid spikes.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControllerHealthMonitor {
    pub active_device_name: Option<String>,
    pub status: ControllerStatus,
    pub disconnect_count: u64,
    pub invalid_packet_count: u64,
    pub last_valid_throttle: f64,
    pub last_valid_collective: f64,
    stale_ticks: u32,
}

impl Default for ControllerHealthMonitor {
    fn default() -> Self {
        Self {
            active_device_name: None,
            status: ControllerStatus::KeyboardFallbackOnly,
            disconnect_count: 0,
            invalid_packet_count: 0,
            last_valid_throttle: 0.5,
            last_valid_collective: 0.5,
            stale_ticks: 0,
        }
    }
}

impl ControllerHealthMonitor {
    pub fn mark_connected(&mut self, name: impl Into<String>) {
        self.active_device_name = Some(name.into());
        self.status = ControllerStatus::Connected;
        self.stale_ticks = 0;
    }

    pub fn mark_disconnected(&mut self) {
        if self.status == ControllerStatus::Connected {
            self.disconnect_count += 1;
        }
        self.status = ControllerStatus::DisconnectedSafeHold;
    }

    /// Validates incoming controller axes; on disconnect or non-finite/out-of-range spikes,
    /// holds neutral cyclic/stick and preserves last safe throttle/collective.
    pub fn apply_or_safe_hold(
        &mut self,
        device_present: bool,
        axes_ok: bool,
        inputs: &mut ControlInputs,
    ) -> ControllerStatus {
        if !device_present {
            if self.status == ControllerStatus::Connected {
                self.disconnect_count += 1;
                self.status = ControllerStatus::DisconnectedSafeHold;
            }
        } else if !axes_ok {
            self.invalid_packet_count += 1;
            self.status = ControllerStatus::InvalidSignalHold;
        } else {
            self.status = ControllerStatus::Connected;
            self.stale_ticks = 0;
            self.last_valid_throttle = inputs.throttle;
            self.last_valid_collective = inputs.collective;
            return self.status;
        }

        if matches!(
            self.status,
            ControllerStatus::DisconnectedSafeHold | ControllerStatus::InvalidSignalHold
        ) {
            inputs.aileron = 0.0;
            inputs.elevator = 0.0;
            inputs.rudder = 0.0;
            inputs.throttle = self.last_valid_throttle;
            inputs.collective = self.last_valid_collective;
        }
        self.status
    }
}
