//! Synthesized cockpit aural callout chimes (GPWS altitude tones, Low Rotor horn, Morse VOR/ILS ident).

use crate::SAMPLE_RATE_HZ;
use serde::{Deserialize, Serialize};
use std::f32::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CockpitCalloutKind {
    DecisionHeightMinimums,
    GpwsSinkRatePullUp,
    TcasTrafficChime,
    LowRotorRpmHorn,
    AltitudeWarningTone,
    GearNotDownHorn,
}

/// Synthesizes distinct dual/modulated cockpit alert chime waveforms at `SAMPLE_RATE_HZ`.
pub fn synthesize_callout_pcm(kind: CockpitCalloutKind, duration_ms: u32) -> Vec<i16> {
    let n = ((SAMPLE_RATE_HZ as u64 * duration_ms.clamp(100, 3000) as u64) / 1000) as usize;
    let mut pcm = Vec::with_capacity(n);
    let dt = 1.0 / SAMPLE_RATE_HZ as f32;

    for i in 0..n {
        let t = i as f32 * dt;
        let sample = match kind {
            CockpitCalloutKind::DecisionHeightMinimums => {
                // Crisp C6 -> E6 two-note chime
                let f = if t < (duration_ms as f32 * 0.0005) { 1046.5 } else { 1318.5 };
                let env = (1.0 - (t * 2.5).fract()).clamp(0.1, 1.0);
                (t * f * TAU).sin() * 0.45 * env
            }
            CockpitCalloutKind::GpwsSinkRatePullUp => {
                // Rapidly sweeping siren 520 Hz <-> 980 Hz
                let sweep = 750.0 + 230.0 * (t * 16.0).sin();
                (t * sweep * TAU).sin() * 0.55
            }
            CockpitCalloutKind::TcasTrafficChime => {
                // Pulsed 880 Hz + 1760 Hz chime
                let gate = if (t * 6.0).fract() < 0.6 { 1.0 } else { 0.0 };
                ((t * 880.0 * TAU).sin() * 0.35 + (t * 1760.0 * TAU).sin() * 0.20) * gate
            }
            CockpitCalloutKind::LowRotorRpmHorn => {
                // Steady harsh helicopter 380 Hz dual saw-like horn
                let sq = (t * 380.0 * TAU).sin() + 0.33 * (t * 1140.0 * TAU).sin();
                (sq * 0.42).clamp(-0.8, 0.8)
            }
            CockpitCalloutKind::AltitudeWarningTone => {
                // Clean 660 Hz single-second C-chord chime
                (t * 660.0 * TAU).sin() * 0.38
            }
            CockpitCalloutKind::GearNotDownHorn => {
                // Intermittent 440 Hz warning buzz
                let gate = if (t * 3.5).fract() < 0.55 { 1.0 } else { 0.0 };
                (t * 440.0 * TAU).sin() * 0.48 * gate
            }
        };
        pcm.push((sample.clamp(-0.95, 0.95) * 32760.0) as i16);
    }
    pcm
}

/// Synthesizes 1020 Hz Morse audio ident wave for any NAVAID morse pattern (e.g. ".--. .- .").
pub fn synthesize_morse_ident_pcm(morse: &str) -> Vec<i16> {
    let dot_samples = (SAMPLE_RATE_HZ as usize * 75) / 1000;
    let freq = 1020.0_f32;
    let dt = 1.0 / SAMPLE_RATE_HZ as f32;
    let mut out = Vec::new();
    let mut phase = 0.0_f32;

    let push_tone = |buf: &mut Vec<i16>, count: usize, on: bool, phase: &mut f32| {
        for _ in 0..count {
            *phase = (*phase + freq * dt).fract();
            let v = if on { (*phase * TAU).sin() * 0.36 * 32760.0 } else { 0.0 };
            buf.push(v as i16);
        }
    };

    for ch in morse.chars() {
        match ch {
            '.' => {
                push_tone(&mut out, dot_samples, true, &mut phase);
                push_tone(&mut out, dot_samples, false, &mut phase);
            }
            '-' => {
                push_tone(&mut out, dot_samples * 3, true, &mut phase);
                push_tone(&mut out, dot_samples, false, &mut phase);
            }
            ' ' => {
                push_tone(&mut out, dot_samples * 2, false, &mut phase);
            }
            _ => {}
        }
    }
    out
}
