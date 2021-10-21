//! Pure-CPU atmospheric cloud horizon band, rain streak overlay, solar water glint,
//! and rotor downwash ground dust particle rasterizer for `wd-render-soft`.

use wd_scenery::SkyLightingState;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SoftAtmosphereStats {
    pub cloud_pixels_drawn: usize,
    pub rain_streaks_drawn: usize,
    pub water_glint_pixels: usize,
}

/// Applies deterministic horizon cloud puffs, diagonal wind-sheared rain streaks,
/// and sun-horizon specular shimmer directly onto the CPU framebuffer before 2D HUD overlays.
pub fn apply_soft_atmosphere_and_particles(
    rgba: &mut [u8],
    width: u32,
    height: u32,
    lighting: &SkyLightingState,
    sim_time_s: f64,
    indicated_airspeed_kt: f64,
    agl_m: f64,
    is_rotorcraft: bool,
) -> SoftAtmosphereStats {
    let mut stats = SoftAtmosphereStats {
        cloud_pixels_drawn: 0,
        rain_streaks_drawn: 0,
        water_glint_pixels: 0,
    };
    if width < 16 || height < 16 || rgba.len() < (width * height * 4) as usize {
        return stats;
    }

    let w_i = width as i32;
    let h_i = height as i32;
    let horizon_y = (h_i as f32 * 0.48) as i32;

    // 1. Stratified multi-octave horizon cloud band & upper cirrus wisps
    if lighting.cloud_coverage > 0.08 {
        let band_top = (horizon_y - (h_i / 4)).max(0);
        let band_bot = (horizon_y + 4).min(h_i - 1);
        let scroll = (sim_time_s * 14.0) as f32;
        for y in band_top..=band_bot {
            let v = (y - band_top) as f32 / (band_bot - band_top).max(1) as f32;
            let vert_env = (v * std::f32::consts::PI).sin().powf(1.3);
            for x in 0..w_i {
                let fx = x as f32 * 0.032 + scroll * 0.08;
                let fy = y as f32 * 0.085;
                let n1 = (fx * 1.1 + fy * 0.7).sin() * 0.5 + 0.5;
                let n2 = (fx * 2.7 - fy * 1.9 + 1.2).cos() * 0.5 + 0.5;
                let density = (n1 * 0.65 + n2 * 0.35) * vert_env;
                let threshold = 1.0 - (lighting.cloud_coverage * 0.72).clamp(0.05, 0.78);
                if density > threshold {
                    let alpha = ((density - threshold) / (1.0 - threshold).max(0.05)).clamp(0.0, 0.68);
                    let lit = (0.72 + lighting.sun_dir_yup.y.max(0.0) * 0.28).clamp(0.25, 1.0);
                    let cr = (lighting.sun_color[0] * 0.35 + 0.65) * 245.0 * lit;
                    let cg = (lighting.sun_color[1] * 0.32 + 0.66) * 246.0 * lit;
                    let cb = (lighting.sun_color[2] * 0.25 + 0.75) * 252.0 * lit;
                    blend_pixel_alpha(rgba, width, x, y, [cr as u8, cg as u8, cb as u8], alpha * 0.55);
                    stats.cloud_pixels_drawn += 1;
                }
            }
        }
    }

    // 2. Solar horizon specular highlight strip on clear/golden-hour/low-sun presets
    if lighting.sun_dir_yup.y > -0.04 && lighting.sun_dir_yup.y < 0.55 {
        let glint_y_start = (horizon_y + 2).min(h_i - 1);
        let glint_y_end = (horizon_y + h_i / 10).min(h_i - 1);
        let cx = w_i / 2 + (lighting.sun_dir_yup.x * (w_i as f32 * 0.35)) as i32;
        for y in glint_y_start..=glint_y_end {
            let spread = 14 + (y - glint_y_start) * 3;
            let row_phase = (y as f32 * 0.8 + sim_time_s as f32 * 5.0).sin() * 0.5 + 0.5;
            if row_phase > 0.35 {
                for x in (cx - spread).max(0)..=(cx + spread).min(w_i - 1) {
                    let dist = ((x - cx) as f32).abs() / spread.max(1) as f32;
                    let shimmer = (1.0 - dist).powf(2.0) * row_phase * 0.22;
                    blend_pixel_alpha(rgba, width, x, y, [255, 232, 182], shimmer);
                    stats.water_glint_pixels += 1;
                }
            }
        }
    }

    // 3. Directional windscreen rain streaks scaled by rain_intensity & airspeed
    if lighting.rain_intensity > 0.12 {
        let streak_count = (lighting.rain_intensity * 90.0) as usize;
        let streak_len = (6.0 + (indicated_airspeed_kt as f32 * 0.08).min(12.0)) as i32;
        let fall_phase = (sim_time_s * 140.0) as i32;
        for i in 0..streak_count {
            let seed = ((i as u32).wrapping_mul(2654435761)) ^ (i as u32 * 97);
            let x0 = (seed % width) as i32;
            let y0 = (((seed >> 8) as i32 + fall_phase * ((i as i32 % 3) + 1)) % h_i).abs();
            for step in 0..streak_len {
                let px = x0 - (step / 2);
                let py = y0 + step;
                if px >= 0 && px < w_i && py >= 0 && py < h_i {
                    blend_pixel_alpha(rgba, width, px, py, [205, 224, 245], 0.36);
                }
            }
            stats.rain_streaks_drawn += 1;
        }
    }

    // 4. Rotor downwash dust haze band in ground effect (< 14 m AGL)
    if is_rotorcraft && agl_m < 14.0 {
        let intensity = ((14.0 - agl_m) / 14.0).clamp(0.0, 1.0) as f32 * 0.28;
        let y_start = (h_i * 72 / 100).min(h_i - 1);
        let y_end = (h_i * 92 / 100).min(h_i - 1);
        let swirl = (sim_time_s * 7.0) as f32;
        for y in y_start..=y_end {
            for x in (0..w_i).step_by(3) {
                let wave = ((x as f32 * 0.09 + swirl).sin() * 0.5 + 0.5) * intensity;
                if wave > 0.06 {
                    blend_pixel_alpha(rgba, width, x, y, [175, 162, 140], wave);
                }
            }
        }
    }

    stats
}

#[inline]
fn blend_pixel_alpha(rgba: &mut [u8], width: u32, x: i32, y: i32, rgb: [u8; 3], alpha: f32) {
    let idx = ((y as u32 * width + x as u32) * 4) as usize;
    let a = alpha.clamp(0.0, 1.0);
    let inv = 1.0 - a;
    rgba[idx] = (rgba[idx] as f32 * inv + rgb[0] as f32 * a).min(255.0) as u8;
    rgba[idx + 1] = (rgba[idx + 1] as f32 * inv + rgb[1] as f32 * a).min(255.0) as u8;
    rgba[idx + 2] = (rgba[idx + 2] as f32 * inv + rgb[2] as f32 * a).min(255.0) as u8;
}
