//! Ambient aerodynamic slipstream, precipitation pitter-patter, flap/gear actuator motors,
//! and paved/turf rolling ground rumble DSP synthesizer for `wd-audio`.

use crate::SAMPLE_RATE_HZ;
use serde::{Deserialize, Serialize};
use std::f32::consts::TAU;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AmbientCockpitParams {
    pub airspeed_kt: f32,
    pub rain_intensity: f32,
    pub flaps_in_transit: bool,
    pub gear_in_transit: bool,
    pub on_ground: bool,
    pub on_turf: bool,
    pub ground_speed_kt: f32,
    pub rotorcraft: bool,
}

#[derive(Debug, Clone)]
pub struct AmbientCockpitDsp {
    rng_state: u32,
    lp_state: f32,
    hp_state: f32,
    prev_sample: f32,
    actuator_phase: f32,
    gear_pump_phase: f32,
    rumble_phase: f32,
}

impl Default for AmbientCockpitDsp {
    fn default() -> Self {
        Self::new()
    }
}

impl AmbientCockpitDsp {
    pub fn new() -> Self {
        Self {
            rng_state: 0x9E37_79B9,
            lp_state: 0.0,
            hp_state: 0.0,
            prev_sample: 0.0,
            actuator_phase: 0.0,
            gear_pump_phase: 0.0,
            rumble_phase: 0.0,
        }
    }

    #[inline]
    fn next_white_noise(&mut self) -> f32 {
        self.rng_state ^= self.rng_state << 13;
        self.rng_state ^= self.rng_state >> 17;
        self.rng_state ^= self.rng_state << 5;
        (self.rng_state as f32 / u32::MAX as f32) * 2.0 - 1.0
    }

    /// Synthesizes ambient non-engine cockpit acoustic layers matching dynamic airspeed,
    /// precipitation intensity, electro-hydraulic actuators, and landing gear roll surface.
    pub fn synthesize_ambient_pcm(&mut self, params: &AmbientCockpitParams, sample_count: usize) -> Vec<i16> {
        let mut out = Vec::with_capacity(sample_count);
        let dt = 1.0 / SAMPLE_RATE_HZ as f32;

        // Dynamic pressure-like gain scaling (IAS^1.6)
        let ias_norm = (params.airspeed_kt / 160.0).clamp(0.0, 2.0);
        let slipstream_gain = 0.04 + 0.22 * ias_norm.powf(1.55);
        let lp_alpha = (0.04 + ias_norm * 0.14).clamp(0.03, 0.35);

        let rain_prob = params.rain_intensity.clamp(0.0, 1.0) * 0.018;

        for _ in 0..sample_count {
            let white = self.next_white_noise();
            // 1. Pinkish filtered slipstream roar
            self.lp_state = self.lp_state + lp_alpha * (white - self.lp_state);
            let mut acc = self.lp_state * slipstream_gain;

            // 2. Crisp high-pass raindrop transient pings on windscreen
            if rain_prob > 0.0005 {
                let trig = ((self.rng_state & 0xFFFF) as f32) / 65535.0;
                if trig < rain_prob {
                    acc += white * (0.28 + 0.22 * params.rain_intensity);
                }
                self.hp_state = 0.88 * (self.hp_state + acc - self.prev_sample);
                acc += self.hp_state * 0.25 * params.rain_intensity;
            }
            self.prev_sample = acc;

            // 3. Flap electric actuator hum (dual harmonic 310 Hz + 620 Hz)
            if params.flaps_in_transit {
                self.actuator_phase = (self.actuator_phase + 310.0 * dt) % 1.0;
                acc += (self.actuator_phase * TAU).sin() * 0.14
                    + (self.actuator_phase * 2.0 * TAU).sin() * 0.06;
            }

            // 4. Retractable landing gear hydraulic pump whine (175 Hz + 525 Hz pulsations)
            if params.gear_in_transit {
                self.gear_pump_phase = (self.gear_pump_phase + 175.0 * dt) % 1.0;
                let pulse = 0.7 + 0.3 * (self.gear_pump_phase * 0.25 * TAU).sin();
                acc += ((self.gear_pump_phase * TAU).sin() * 0.16
                    + (self.gear_pump_phase * 3.0 * TAU).sin() * 0.08)
                    * pulse;
            }

            // 5. Wheel roll & centerline light bumps / turf clatter
            if params.on_ground && !params.rotorcraft && params.ground_speed_kt > 3.0 {
                let roll_hz = (params.ground_speed_kt * 1.15).clamp(6.0, 95.0);
                self.rumble_phase = (self.rumble_phase + roll_hz * dt) % 1.0;
                let surface_rough = if params.on_turf { 0.20 } else { 0.09 };
                acc += (self.rumble_phase * TAU).sin() * surface_rough * (params.ground_speed_kt / 60.0).min(1.0);
            }

            let clamped = acc.clamp(-0.92, 0.92);
            out.push((clamped * 32_767.0) as i16);
        }

        out
    }
}
