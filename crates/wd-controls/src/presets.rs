//! Hardware HOTAS & gamepad calibration templates, expo curve diagnostics, and sensitivity presets.

use crate::binding::{AxisCurve, ControlAxis, ControlBindingProfile, DeviceKind};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardwarePresetTemplate {
    KeyboardMousePrecision,
    ThrustmasterT16000Hotas,
    HoneycombYokeQuadrant,
    GamepadDualAnalog,
    HelicopterCyclicPedalRig,
}

impl HardwarePresetTemplate {
    pub fn display_name(self) -> &'static str {
        match self {
            Self::KeyboardMousePrecision => "Keyboard & Mouse Precision Trim",
            Self::ThrustmasterT16000Hotas => "Thrustmaster T.16000M FCS HOTAS",
            Self::HoneycombYokeQuadrant => "Honeycomb Alpha Yoke & Bravo Quadrant",
            Self::GamepadDualAnalog => "Xbox / DualSense Dual-Stick Controller",
            Self::HelicopterCyclicPedalRig => "Rotorcraft Full-Throw Cyclic & Anti-Torque Pedals",
        }
    }

    pub fn build_profile(self) -> ControlBindingProfile {
        let mut p = ControlBindingProfile::default_hotas();
        match self {
            Self::KeyboardMousePrecision => {
                p.profile_name = self.display_name().into();
                p.device_kind = DeviceKind::KeyboardMouse;
                set_expo(&mut p.axes, ControlAxis::Roll, 0.0, 0.15, 0.85);
                set_expo(&mut p.axes, ControlAxis::Pitch, 0.0, 0.15, 0.85);
            }
            Self::ThrustmasterT16000Hotas => {
                p.profile_name = self.display_name().into();
                p.device_kind = DeviceKind::HotasJoystick;
                set_expo(&mut p.axes, ControlAxis::Roll, 0.04, 0.25, 1.0);
                set_expo(&mut p.axes, ControlAxis::Pitch, 0.04, 0.28, 1.0);
                set_expo(&mut p.axes, ControlAxis::Yaw, 0.06, 0.35, 0.95);
            }
            Self::HoneycombYokeQuadrant => {
                p.profile_name = self.display_name().into();
                p.device_kind = DeviceKind::HotasJoystick;
                set_expo(&mut p.axes, ControlAxis::Roll, 0.02, 0.12, 1.0);
                set_expo(&mut p.axes, ControlAxis::Pitch, 0.02, 0.14, 1.0);
            }
            Self::GamepadDualAnalog => {
                p.profile_name = self.display_name().into();
                p.device_kind = DeviceKind::Gamepad;
                set_expo(&mut p.axes, ControlAxis::Roll, 0.09, 0.42, 0.92);
                set_expo(&mut p.axes, ControlAxis::Pitch, 0.09, 0.42, 0.92);
                set_expo(&mut p.axes, ControlAxis::Yaw, 0.11, 0.48, 0.88);
            }
            Self::HelicopterCyclicPedalRig => {
                p.profile_name = self.display_name().into();
                p.device_kind = DeviceKind::HotasJoystick;
                // Helicopter extended cyclic needs linear precision near center (low expo)
                set_expo(&mut p.axes, ControlAxis::Roll, 0.015, 0.05, 1.0);
                set_expo(&mut p.axes, ControlAxis::Pitch, 0.015, 0.05, 1.0);
                set_expo(&mut p.axes, ControlAxis::Collective, 0.02, 0.0, 1.0);
                set_expo(&mut p.axes, ControlAxis::Yaw, 0.02, 0.10, 1.0);
            }
        }
        p
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AxisCurveDiagnostics {
    pub axis: ControlAxis,
    pub sample_points_in: Vec<f64>,
    pub sample_points_out: Vec<f64>,
    pub monotonic_non_decreasing: bool,
    pub center_deadzone_zero: bool,
}

pub fn diagnose_axis_curve(axis: ControlAxis, curve: &AxisCurve) -> AxisCurveDiagnostics {
    let inputs = [-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0];
    let mut outputs = Vec::with_capacity(inputs.len());
    for raw in inputs {
        outputs.push(curve.apply_raw(raw));
    }
    let mono = outputs.windows(2).all(|w| w[1] >= w[0] - 1e-9);
    let cz = curve.apply_raw(curve.raw_center).abs() < 1e-9;
    AxisCurveDiagnostics {
        axis,
        sample_points_in: inputs.to_vec(),
        sample_points_out: outputs,
        monotonic_non_decreasing: mono,
        center_deadzone_zero: cz,
    }
}

fn set_expo(
    axes: &mut BTreeMap<ControlAxis, AxisCurve>,
    axis: ControlAxis,
    deadzone: f64,
    expo: f64,
    sensitivity: f64,
) {
    if let Some(c) = axes.get_mut(&axis) {
        c.deadzone = deadzone;
        c.expo = expo;
        c.sensitivity = sensitivity;
    }
}
