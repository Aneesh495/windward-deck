//! Control-loading Force Feedback (FFB) model synthesizing dynamic pressure hinge stiffness,
//! stick-shaker stall warning buffeting, Vne flutter, main-rotor 1P/NP vibration, and gear rumble.

use serde::{Deserialize, Serialize};
use wd_sim::SimTelemetry;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ForceFeedbackFrame {
    pub spring_stiffness_pitch: f64,
    pub spring_stiffness_roll: f64,
    pub trim_neutral_offset_pitch: f64,
    pub shaker_amplitude: f64,
    pub shaker_freq_hz: f64,
    pub runway_bump_impulse: f64,
    pub rotor_vibration_amp: f64,
}

/// Computes normalized force-feedback actuator commands from instantaneous `SimTelemetry`.
pub fn compute_force_feedback(
    tel: &SimTelemetry,
    trim_pitch: f64,
    vno_kt: f64,
    is_rotorcraft: bool,
) -> ForceFeedbackFrame {
    let ias_norm = (tel.ias_kt / vno_kt.max(60.0)).clamp(0.0, 1.5);
    // Aerodynamic hinge moment stiffness scales with dynamic pressure (~IAS^2), clamped cleanly
    let q_scale = if is_rotorcraft {
        0.22
    } else {
        (0.18 + 0.72 * ias_norm * ias_norm).clamp(0.18, 1.0)
    };

    let (shaker_amp, shaker_hz) = if tel.stall_warning && !tel.on_ground {
        (0.85, 24.0)
    } else if tel.overspeed_warning {
        (0.62, 34.0)
    } else if tel.vrs_warning {
        (0.75, 16.0)
    } else {
        (0.0, 0.0)
    };

    let bump = if tel.on_ground && tel.ground_speed_kt > 4.0 {
        let surface_mul = if tel.on_prepared_surface { 0.35 } else { 0.90 };
        ((tel.sim_time_s * tel.ground_speed_kt * 0.45).sin().abs()) * surface_mul * (tel.ground_speed_kt / 60.0).min(1.0)
    } else {
        0.0
    };

    let rotor_vib = if is_rotorcraft && tel.rotor_rpm_pct > 20.0 {
        (0.18 + (tel.low_rotor_rpm_warning as u8 as f64) * 0.45).clamp(0.0, 0.85)
    } else {
        0.0
    };

    ForceFeedbackFrame {
        spring_stiffness_pitch: q_scale,
        spring_stiffness_roll: q_scale * 0.92,
        trim_neutral_offset_pitch: trim_pitch.clamp(-0.6, 0.6),
        shaker_amplitude: shaker_amp,
        shaker_freq_hz: shaker_hz,
        runway_bump_impulse: bump,
        rotor_vibration_amp: rotor_vib,
    }
}
