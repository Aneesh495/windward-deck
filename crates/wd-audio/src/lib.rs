//! Procedural multi-harmonic aviation audio synthesis and deterministic WAV telemetry export.

pub mod ambient_cockpit;
pub mod cockpit_voices;

pub use ambient_cockpit::{AmbientCockpitDsp, AmbientCockpitParams};
pub use cockpit_voices::{synthesize_callout_pcm, synthesize_morse_ident_pcm, CockpitCalloutKind};

use serde::{Deserialize, Serialize};
use std::f32::consts::TAU;
use std::path::Path;
use wd_aircraft::{AircraftSpec, EngineKind};
use wd_sim::SimTelemetry;

pub const SAMPLE_RATE_HZ: u32 = 22_050;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AudioMixTelemetry {
    pub engine_hz: f32,
    pub blade_slap_hz: f32,
    pub wind_gain: f32,
    pub stall_tone_active: bool,
    pub overspeed_tone_active: bool,
    pub vrs_buffet_gain: f32,
    pub tire_chirp_active: bool,
    pub rms_level: f32,
    pub provenance_license: String,
}

#[derive(Debug, Clone)]
pub struct ProceduralAudioEngine {
    phase_engine: f32,
    phase_blade: f32,
    phase_warn: f32,
    phase_chirp: f32,
    chirp_env: f32,
    prev_on_ground: bool,
    noise_seed: u32,
}

impl Default for ProceduralAudioEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl ProceduralAudioEngine {
    pub fn new() -> Self {
        Self {
            phase_engine: 0.0,
            phase_blade: 0.0,
            phase_warn: 0.0,
            phase_chirp: 0.0,
            chirp_env: 0.0,
            prev_on_ground: true,
            noise_seed: 0x1357_9BDF,
        }
    }

    pub fn synthesize_frame(
        &mut self,
        spec: &AircraftSpec,
        tel: &SimTelemetry,
        num_samples: usize,
    ) -> (Vec<i16>, AudioMixTelemetry) {
        let mut out = Vec::with_capacity(num_samples);
        let pwr = (tel.engine_power_pct / 100.0).clamp(0.0, 1.0) as f32;
        let wind_gain = (tel.ias_kt as f32 / 180.0).clamp(0.02, 0.55);

        let (engine_hz, blade_slap_hz) = match spec.propulsion.kind {
            EngineKind::PistonProp => (42.0 + 72.0 * pwr, 45.0 + 85.0 * pwr),
            EngineKind::Turboprop => (190.0 + 240.0 * pwr, 52.0 + 40.0 * pwr),
            EngineKind::Turbofan => (310.0 + 520.0 * pwr, 0.0),
            EngineKind::UnpoweredGlider => (0.0, 0.0),
            EngineKind::PistonRotor => (48.0 + 68.0 * pwr, 17.0 * (tel.rotor_rpm_pct as f32 / 100.0)),
            EngineKind::TurboshaftRotor => (260.0 + 340.0 * pwr, 21.6 * (tel.rotor_rpm_pct as f32 / 100.0)),
        };

        let warn_hz = if tel.stall_warning {
            680.0
        } else if tel.overspeed_warning || tel.low_rotor_rpm_warning {
            920.0
        } else {
            0.0
        };
        let vrs_gain = if tel.vrs_warning { 0.35 } else { 0.0 };

        // Trigger tire spin-up chirp on airborne -> ground touchdown transition with forward speed
        if !self.prev_on_ground && tel.on_ground && tel.ground_speed_kt > 18.0 {
            self.chirp_env = 1.0;
        }
        self.prev_on_ground = tel.on_ground;
        let tire_chirp_active = self.chirp_env > 0.05;

        let dt = 1.0 / SAMPLE_RATE_HZ as f32;
        let mut sum_sq = 0.0_f64;

        for _ in 0..num_samples {
            self.phase_engine = (self.phase_engine + engine_hz * dt).fract();
            self.phase_blade = (self.phase_blade + blade_slap_hz * dt).fract();
            self.phase_warn = (self.phase_warn + warn_hz * dt).fract();
            self.phase_chirp = (self.phase_chirp + 1380.0 * dt).fract();

            // Deterministic xorshift wind noise
            self.noise_seed ^= self.noise_seed << 13;
            self.noise_seed ^= self.noise_seed >> 17;
            self.noise_seed ^= self.noise_seed << 5;
            let noise = ((self.noise_seed & 0xFFFF) as f32 / 32768.0) - 1.0;

            let mut sample = noise * wind_gain * 0.25;
            if engine_hz > 1.0 {
                let s1 = (self.phase_engine * TAU).sin();
                let s2 = (self.phase_engine * TAU * 2.0).sin() * 0.45;
                let s3 = (self.phase_engine * TAU * 3.0).sin() * 0.18;
                sample += (s1 + s2 + s3) * (0.14 + 0.22 * pwr);
            }
            if blade_slap_hz > 1.0 {
                let blade_pulse = ((self.phase_blade * TAU).sin()).powi(3);
                sample += blade_pulse * (0.18 + vrs_gain);
            }
            if warn_hz > 1.0 {
                let gate = if (self.phase_warn * 4.0).fract() < 0.6 { 1.0 } else { 0.0 };
                sample += (self.phase_warn * TAU).sin() * 0.24 * gate;
            }
            if self.chirp_env > 0.01 {
                sample += ((self.phase_chirp * TAU).sin() * 0.45 + noise * 0.35) * self.chirp_env;
                self.chirp_env *= 0.9985;
            }

            let clamped = sample.clamp(-0.95, 0.95);
            sum_sq += (clamped as f64) * (clamped as f64);
            out.push((clamped * 32760.0) as i16);
        }

        let rms = (sum_sq / num_samples.max(1) as f64).sqrt() as f32;
        let mix = AudioMixTelemetry {
            engine_hz,
            blade_slap_hz,
            wind_gain,
            stall_tone_active: tel.stall_warning,
            overspeed_tone_active: tel.overspeed_warning || tel.low_rotor_rpm_warning,
            vrs_buffet_gain: vrs_gain,
            tire_chirp_active,
            rms_level: rms,
            provenance_license: "MIT - Windward Deck Procedural Synthesizer".into(),
        };
        (out, mix)
    }
}

pub fn write_pcm_wav(path: &Path, samples: &[i16], sample_rate_hz: u32) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let data_bytes = (samples.len() * 2) as u32;
    let riff_size = 36 + data_bytes;
    let mut buf = Vec::with_capacity(44 + data_bytes as usize);
    buf.extend_from_slice(b"RIFF");
    buf.extend_from_slice(&riff_size.to_le_bytes());
    buf.extend_from_slice(b"WAVE");
    buf.extend_from_slice(b"fmt ");
    buf.extend_from_slice(&16u32.to_le_bytes());
    buf.extend_from_slice(&1u16.to_le_bytes()); // PCM
    buf.extend_from_slice(&1u16.to_le_bytes()); // Mono
    buf.extend_from_slice(&sample_rate_hz.to_le_bytes());
    buf.extend_from_slice(&(sample_rate_hz * 2).to_le_bytes());
    buf.extend_from_slice(&2u16.to_le_bytes());
    buf.extend_from_slice(&16u16.to_le_bytes());
    buf.extend_from_slice(b"data");
    buf.extend_from_slice(&data_bytes.to_le_bytes());
    for &s in samples {
        buf.extend_from_slice(&s.to_le_bytes());
    }
    std::fs::write(path, buf)
}
