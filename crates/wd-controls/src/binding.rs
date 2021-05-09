//! Bindable HOTAS/joystick axis curves, keyboard/mouse mapping, and versioned atomic persistence.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;
use thiserror::Error;
use wd_sim::ControlInputs;

pub const CONTROL_SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum ControlError {
    #[error("unsupported control config schema version {found}, expected {expected}")]
    UnsupportedVersion { found: u32, expected: u32 },
    #[error("invalid axis curve for {axis:?}: {reason}")]
    InvalidCurve { axis: ControlAxis, reason: String },
    #[error("calibration failed: {0}")]
    CalibrationFailed(String),
    #[error("replay integrity error: {0}")]
    ReplayIntegrity(String),
    #[error("io/serialization error: {0}")]
    Io(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControlAxis {
    Roll,
    Pitch,
    Yaw,
    Throttle,
    Collective,
    PropPitch,
    Mixture,
    ToeBrakeLeft,
    ToeBrakeRight,
    FreeLookYaw,
    FreeLookPitch,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DeviceKind {
    KeyboardMouse,
    HotasJoystick,
    Gamepad,
    HeadsetTracker,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HotasAction {
    FlapsUp,
    FlapsDown,
    GearToggle,
    SpoilersToggle,
    ParkingBrakeToggle,
    TrimNoseUp,
    TrimNoseDown,
    CameraNext,
    PauseToggle,
    TimeAccelCycle,
    ChecklistToggle,
    MapToggle,
    ResetView,
    TowRelease,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AxisCurve {
    pub raw_min: f64,
    pub raw_center: f64,
    pub raw_max: f64,
    pub deadzone: f64,
    pub expo: f64,
    pub sensitivity: f64,
    pub invert: bool,
    pub symmetric: bool,
}

impl AxisCurve {
    pub fn symmetric_default() -> Self {
        Self {
            raw_min: -1.0,
            raw_center: 0.0,
            raw_max: 1.0,
            deadzone: 0.04,
            expo: 0.25,
            sensitivity: 1.0,
            invert: false,
            symmetric: true,
        }
    }

    pub fn unipolar_default() -> Self {
        Self {
            raw_min: -1.0,
            raw_center: 0.0,
            raw_max: 1.0,
            deadzone: 0.02,
            expo: 0.0,
            sensitivity: 1.0,
            invert: false,
            symmetric: false,
        }
    }

    pub fn validate(&self, axis: ControlAxis) -> Result<(), ControlError> {
        let vals = [
            self.raw_min,
            self.raw_center,
            self.raw_max,
            self.deadzone,
            self.expo,
            self.sensitivity,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(ControlError::InvalidCurve {
                axis,
                reason: "non-finite calibration parameter".into(),
            });
        }
        if self.raw_max <= self.raw_min + 0.05 {
            return Err(ControlError::InvalidCurve {
                axis,
                reason: "raw_max must exceed raw_min by at least 0.05".into(),
            });
        }
        if self.symmetric && (self.raw_center <= self.raw_min || self.raw_center >= self.raw_max) {
            return Err(ControlError::InvalidCurve {
                axis,
                reason: "raw_center must lie strictly between raw_min and raw_max".into(),
            });
        }
        if !(0.0..=0.40).contains(&self.deadzone) {
            return Err(ControlError::InvalidCurve {
                axis,
                reason: "deadzone must be in [0.0, 0.40]".into(),
            });
        }
        if !(0.0..=1.0).contains(&self.expo) {
            return Err(ControlError::InvalidCurve {
                axis,
                reason: "expo must be in [0.0, 1.0]".into(),
            });
        }
        if !(0.1..=2.5).contains(&self.sensitivity) {
            return Err(ControlError::InvalidCurve {
                axis,
                reason: "sensitivity must be in [0.1, 2.5]".into(),
            });
        }
        Ok(())
    }

    /// Maps a raw device axis sample through calibration bounds, deadzone, expo, and sensitivity.
    pub fn apply_raw(&self, raw: f64) -> f64 {
        if !raw.is_finite() {
            return if self.symmetric { 0.0 } else { 0.0 };
        }
        let mut norm = if self.symmetric {
            if raw >= self.raw_center {
                ((raw - self.raw_center) / (self.raw_max - self.raw_center).max(1e-4)).clamp(0.0, 1.0)
            } else {
                ((raw - self.raw_center) / (self.raw_center - self.raw_min).max(1e-4)).clamp(-1.0, 0.0)
            }
        } else {
            ((raw - self.raw_min) / (self.raw_max - self.raw_min).max(1e-4)).clamp(0.0, 1.0)
        };

        if self.invert {
            norm = if self.symmetric { -norm } else { 1.0 - norm };
        }

        if self.symmetric {
            let mag = norm.abs();
            if mag <= self.deadzone {
                return 0.0;
            }
            let scaled = ((mag - self.deadzone) / (1.0 - self.deadzone).max(1e-4)).clamp(0.0, 1.0);
            let curved = (1.0 - self.expo) * scaled + self.expo * scaled.powi(3);
            (curved * self.sensitivity).clamp(0.0, 1.0).copysign(norm)
        } else {
            if norm <= self.deadzone {
                return 0.0;
            }
            let scaled = ((norm - self.deadzone) / (1.0 - self.deadzone).max(1e-4)).clamp(0.0, 1.0);
            let curved = (1.0 - self.expo) * scaled + self.expo * scaled.powi(3);
            (curved * self.sensitivity).clamp(0.0, 1.0)
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlBindingProfile {
    pub schema_version: u32,
    pub profile_name: String,
    pub device_kind: DeviceKind,
    pub axes: BTreeMap<ControlAxis, AxisCurve>,
    pub button_actions: BTreeMap<String, HotasAction>,
}

impl Default for ControlBindingProfile {
    fn default() -> Self {
        Self::default_hotas()
    }
}

impl ControlBindingProfile {
    pub fn default_hotas() -> Self {
        let mut axes = BTreeMap::new();
        axes.insert(ControlAxis::Roll, AxisCurve::symmetric_default());
        axes.insert(ControlAxis::Pitch, AxisCurve::symmetric_default());
        axes.insert(
            ControlAxis::Yaw,
            AxisCurve {
                deadzone: 0.06,
                expo: 0.30,
                ..AxisCurve::symmetric_default()
            },
        );
        axes.insert(ControlAxis::Throttle, AxisCurve::unipolar_default());
        axes.insert(ControlAxis::Collective, AxisCurve::unipolar_default());
        axes.insert(ControlAxis::PropPitch, AxisCurve::unipolar_default());
        axes.insert(ControlAxis::Mixture, AxisCurve::unipolar_default());
        axes.insert(ControlAxis::ToeBrakeLeft, AxisCurve::unipolar_default());
        axes.insert(ControlAxis::ToeBrakeRight, AxisCurve::unipolar_default());
        axes.insert(ControlAxis::FreeLookYaw, AxisCurve::symmetric_default());
        axes.insert(ControlAxis::FreeLookPitch, AxisCurve::symmetric_default());

        let mut button_actions = BTreeMap::new();
        button_actions.insert("btn_flaps_down".into(), HotasAction::FlapsDown);
        button_actions.insert("btn_flaps_up".into(), HotasAction::FlapsUp);
        button_actions.insert("btn_gear".into(), HotasAction::GearToggle);
        button_actions.insert("btn_spoilers".into(), HotasAction::SpoilersToggle);
        button_actions.insert("btn_park_brake".into(), HotasAction::ParkingBrakeToggle);
        button_actions.insert("btn_trim_up".into(), HotasAction::TrimNoseUp);
        button_actions.insert("btn_trim_down".into(), HotasAction::TrimNoseDown);
        button_actions.insert("btn_cam".into(), HotasAction::CameraNext);
        button_actions.insert("btn_map".into(), HotasAction::MapToggle);
        button_actions.insert("btn_checklist".into(), HotasAction::ChecklistToggle);
        button_actions.insert("btn_reset_view".into(), HotasAction::ResetView);
        button_actions.insert("btn_tow_release".into(), HotasAction::TowRelease);

        Self {
            schema_version: CONTROL_SCHEMA_VERSION,
            profile_name: "Default Civilian HOTAS".into(),
            device_kind: DeviceKind::HotasJoystick,
            axes,
            button_actions,
        }
    }

    pub fn validate(&self) -> Result<(), ControlError> {
        if self.schema_version != CONTROL_SCHEMA_VERSION {
            return Err(ControlError::UnsupportedVersion {
                found: self.schema_version,
                expected: CONTROL_SCHEMA_VERSION,
            });
        }
        for (&axis, curve) in &self.axes {
            curve.validate(axis)?;
        }
        Ok(())
    }

    pub fn map_raw_axes(&self, raw: &BTreeMap<ControlAxis, f64>, base: &mut ControlInputs) {
        if let Some(&v) = raw.get(&ControlAxis::Roll) {
            if let Some(c) = self.axes.get(&ControlAxis::Roll) {
                base.aileron = c.apply_raw(v);
            }
        }
        if let Some(&v) = raw.get(&ControlAxis::Pitch) {
            if let Some(c) = self.axes.get(&ControlAxis::Pitch) {
                base.elevator = c.apply_raw(v);
            }
        }
        if let Some(&v) = raw.get(&ControlAxis::Yaw) {
            if let Some(c) = self.axes.get(&ControlAxis::Yaw) {
                base.rudder = c.apply_raw(v);
            }
        }
        if let Some(&v) = raw.get(&ControlAxis::Throttle) {
            if let Some(c) = self.axes.get(&ControlAxis::Throttle) {
                base.throttle = c.apply_raw(v);
            }
        }
        if let Some(&v) = raw.get(&ControlAxis::Collective) {
            if let Some(c) = self.axes.get(&ControlAxis::Collective) {
                base.collective = c.apply_raw(v);
            }
        }
        if let Some(&v) = raw.get(&ControlAxis::ToeBrakeLeft) {
            if let Some(c) = self.axes.get(&ControlAxis::ToeBrakeLeft) {
                base.brake_left = c.apply_raw(v);
            }
        }
        if let Some(&v) = raw.get(&ControlAxis::ToeBrakeRight) {
            if let Some(c) = self.axes.get(&ControlAxis::ToeBrakeRight) {
                base.brake_right = c.apply_raw(v);
            }
        }
    }

    pub fn save_atomic(&self, path: &Path) -> Result<(), ControlError> {
        self.validate()?;
        let body = toml::to_string_pretty(self).map_err(|e| ControlError::Io(e.to_string()))?;
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| ControlError::Io(e.to_string()))?;
        }
        let tmp = path.with_extension("toml.tmp");
        std::fs::write(&tmp, body).map_err(|e| ControlError::Io(e.to_string()))?;
        std::fs::rename(&tmp, path).map_err(|e| ControlError::Io(e.to_string()))?;
        Ok(())
    }

    pub fn load_validated(path: &Path) -> Result<Self, ControlError> {
        let text = std::fs::read_to_string(path).map_err(|e| ControlError::Io(e.to_string()))?;
        let prof: Self = toml::from_str(&text).map_err(|e| ControlError::Io(e.to_string()))?;
        prof.validate()?;
        Ok(prof)
    }
}
