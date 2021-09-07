//! Three-dimensional winds aloft, boundary-layer shear, freezing level, and tropopause jet profile.

use serde::{Deserialize, Serialize};
use wd_math::{AtmosphereSample, AtmosphereState, DVec3, KT_TO_MPS, M_TO_FT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WindAloftLayer {
    pub altitude_ft: f64,
    pub wind_from_deg: f64,
    pub speed_kt: f64,
    pub temp_c: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpatialWeatherField {
    pub surface_wind_from_deg: f64,
    pub surface_speed_kt: f64,
    pub gust_kt: f64,
    pub layers: Vec<WindAloftLayer>,
    pub atmosphere: AtmosphereState,
}

impl SpatialWeatherField {
    /// Generates an Ekman-spiral & jetstream-realistic winds-aloft column anchored at surface wind.
    pub fn from_surface(
        surface_from_deg: f64,
        surface_speed_kt: f64,
        gust_kt: f64,
        atmosphere: AtmosphereState,
    ) -> Self {
        let levels = [3000.0, 6000.0, 9000.0, 12000.0, 18000.0, 24000.0, 30000.0, 34000.0];
        let mut layers = Vec::with_capacity(levels.len());
        for (idx, &alt_ft) in levels.iter().enumerate() {
            // Northern Hemisphere Ekman veering (+25 deg clockwise by 9000 ft) + speed aloft ramp
            let veer = ((idx as f64 + 1.0) * 6.5).min(38.0);
            let dir = (surface_from_deg + veer).rem_euclid(360.0);
            let jet_boost = if alt_ft >= 24_000.0 {
                32.0 + (alt_ft - 24_000.0) / 350.0
            } else {
                alt_ft / 750.0
            };
            let spd = (surface_speed_kt * 1.25 + jet_boost).clamp(4.0, 125.0);
            let s = atmosphere.sample(alt_ft * 0.3048);
            layers.push(WindAloftLayer {
                altitude_ft: alt_ft,
                wind_from_deg: dir,
                speed_kt: spd,
                temp_c: s.temp_k - 273.15,
            });
        }
        Self {
            surface_wind_from_deg: surface_from_deg,
            surface_speed_kt,
            gust_kt,
            layers,
            atmosphere,
        }
    }

    /// Interpolates wind velocity (NED m/s) at arbitrary altitude MSL and spatial position.
    pub fn sample_wind_ned(&self, pos_ned_m: DVec3, agl_m: f64, sim_time_s: f64) -> DVec3 {
        let alt_ft = (-pos_ned_m.z) * M_TO_FT;
        let (dir_deg, spd_kt) = self.interpolate_layer(alt_ft, agl_m);
        let gust_wave = if agl_m < 450.0 && self.gust_kt > self.surface_speed_kt {
            let delta = self.gust_kt - self.surface_speed_kt;
            let phase = (sim_time_s * 0.45 + pos_ned_m.x * 0.002 + pos_ned_m.y * 0.003).sin();
            delta * 0.5 * (phase + 1.0)
        } else {
            0.0
        };
        let total_mps = (spd_kt + gust_wave) * KT_TO_MPS;
        let to_rad = (dir_deg + 180.0).to_radians();
        DVec3::new(to_rad.cos() * total_mps, to_rad.sin() * total_mps, 0.0)
    }

    fn interpolate_layer(&self, alt_ft: f64, agl_m: f64) -> (f64, f64) {
        if agl_m < 20.0 || self.layers.is_empty() {
            let friction = (0.72 + (agl_m / 20.0).clamp(0.0, 1.0) * 0.28).clamp(0.7, 1.0);
            return (self.surface_wind_from_deg, self.surface_speed_kt * friction);
        }
        if alt_ft <= self.layers[0].altitude_ft {
            let t = (alt_ft / self.layers[0].altitude_ft.max(100.0)).clamp(0.0, 1.0);
            let dir = lerp_heading(self.surface_wind_from_deg, self.layers[0].wind_from_deg, t);
            let spd = self.surface_speed_kt * (1.0 - t) + self.layers[0].speed_kt * t;
            return (dir, spd);
        }
        for pair in self.layers.windows(2) {
            if alt_ft >= pair[0].altitude_ft && alt_ft <= pair[1].altitude_ft {
                let t = ((alt_ft - pair[0].altitude_ft)
                    / (pair[1].altitude_ft - pair[0].altitude_ft).max(1.0))
                .clamp(0.0, 1.0);
                return (
                    lerp_heading(pair[0].wind_from_deg, pair[1].wind_from_deg, t),
                    pair[0].speed_kt * (1.0 - t) + pair[1].speed_kt * t,
                );
            }
        }
        let last = self.layers.last().unwrap();
        (last.wind_from_deg, last.speed_kt)
    }

    pub fn format_fd_table(&self) -> String {
        let mut s = String::from("FT_MSL   WIND(deg/kt)  TEMP(C)\n");
        for l in &self.layers {
            s.push_str(&format!(
                "{:>6.0}   {:03.0}/{:03.0}       {:+5.1}\n",
                l.altitude_ft,
                l.wind_from_deg,
                l.speed_kt,
                l.temp_c
            ));
        }
        s
    }

    /// Computes estimated 0 deg C freezing level altitude in feet MSL.
    pub fn freezing_level_ft(&self) -> f64 {
        let sl: AtmosphereSample = self.atmosphere.sample(0.0);
        let temp_c = sl.temp_k - 273.15;
        if temp_c <= 0.0 {
            0.0
        } else {
            // Standard lapse 1.98 C per 1000 ft
            (temp_c / 1.98) * 1000.0
        }
    }
}

fn lerp_heading(a_deg: f64, b_deg: f64, t: f64) -> f64 {
    let diff = wd_math::wrap_pi((b_deg - a_deg).to_radians()).to_degrees();
    (a_deg + diff * t).rem_euclid(360.0)
}
