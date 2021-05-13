//! U.S. Standard Atmosphere 1976, airspeed conversions, wind fields, thermals, and Dryden turbulence.

use crate::vec::DVec3;
use crate::{GRAVITY_MPS2, M_TO_FT, PA_PER_INHG};
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

pub const SEA_LEVEL_TEMP_K: f64 = 288.15;
pub const SEA_LEVEL_PRESSURE_PA: f64 = 101_325.0;
pub const SEA_LEVEL_DENSITY_KGM3: f64 = 1.225;
pub const GAS_CONSTANT_AIR: f64 = 287.05287;
pub const GAMMA_AIR: f64 = 1.4;
pub const TROPOSPHERE_LAPSE_K_PER_M: f64 = -0.0065;
pub const TROPOPAUSE_ALT_M: f64 = 11_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AtmosphereState {
    pub sea_level_pressure_pa: f64,
    pub sea_level_temp_offset_k: f64,
}

impl Default for AtmosphereState {
    fn default() -> Self {
        Self {
            sea_level_pressure_pa: SEA_LEVEL_PRESSURE_PA,
            sea_level_temp_offset_k: 0.0,
        }
    }
}

impl AtmosphereState {
    pub fn from_altimeter_inhg(inhg: f64, isa_dev_c: f64) -> Self {
        Self {
            sea_level_pressure_pa: (inhg * PA_PER_INHG).clamp(88_000.0, 106_000.0),
            sea_level_temp_offset_k: isa_dev_c.clamp(-40.0, 40.0),
        }
    }

    pub fn sample(&self, alt_msl_m: f64) -> AtmosphereSample {
        let h = alt_msl_m.clamp(-500.0, 20_000.0);
        let t0 = SEA_LEVEL_TEMP_K + self.sea_level_temp_offset_k;
        let (temp_k, pressure_pa) = if h <= TROPOPAUSE_ALT_M {
            let t = t0 + TROPOSPHERE_LAPSE_K_PER_M * h;
            let exponent = -GRAVITY_MPS2 / (GAS_CONSTANT_AIR * TROPOSPHERE_LAPSE_K_PER_M);
            let p = self.sea_level_pressure_pa * (t / t0).powf(exponent);
            (t.max(180.0), p)
        } else {
            let t_trop = t0 + TROPOSPHERE_LAPSE_K_PER_M * TROPOPAUSE_ALT_M;
            let exponent = -GRAVITY_MPS2 / (GAS_CONSTANT_AIR * TROPOSPHERE_LAPSE_K_PER_M);
            let p_trop = self.sea_level_pressure_pa * (t_trop / t0).powf(exponent);
            let p = p_trop * (-GRAVITY_MPS2 * (h - TROPOPAUSE_ALT_M) / (GAS_CONSTANT_AIR * t_trop)).exp();
            (t_trop.max(180.0), p)
        };

        let density_kgm3 = pressure_pa / (GAS_CONSTANT_AIR * temp_k);
        let speed_of_sound_mps = (GAMMA_AIR * GAS_CONSTANT_AIR * temp_k).sqrt();
        let sigma = density_kgm3 / SEA_LEVEL_DENSITY_KGM3;

        // Pressure altitude & density altitude approximations in feet
        let pressure_alt_m =
            (SEA_LEVEL_TEMP_K / -TROPOSPHERE_LAPSE_K_PER_M)
                * (1.0 - (pressure_pa / SEA_LEVEL_PRESSURE_PA).powf(0.190263));
        let isa_t_at_pa = SEA_LEVEL_TEMP_K + TROPOSPHERE_LAPSE_K_PER_M * pressure_alt_m;
        let density_alt_m = pressure_alt_m + (120.0 * (temp_k - isa_t_at_pa)) / M_TO_FT;

        AtmosphereSample {
            alt_msl_m: h,
            temp_k,
            pressure_pa,
            density_kgm3,
            sigma,
            speed_of_sound_mps,
            pressure_alt_ft: pressure_alt_m * M_TO_FT,
            density_alt_ft: density_alt_m * M_TO_FT,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AtmosphereSample {
    pub alt_msl_m: f64,
    pub temp_k: f64,
    pub pressure_pa: f64,
    pub density_kgm3: f64,
    pub sigma: f64,
    pub speed_of_sound_mps: f64,
    pub pressure_alt_ft: f64,
    pub density_alt_ft: f64,
}

impl AtmosphereSample {
    /// Converts True Airspeed (m/s) to Equivalent/Indicated Airspeed (m/s) in subsonic regime.
    #[inline]
    pub fn tas_to_eas(&self, tas_mps: f64) -> f64 {
        tas_mps * self.sigma.sqrt()
    }

    /// Converts Indicated/Equivalent Airspeed (m/s) to True Airspeed (m/s).
    #[inline]
    pub fn eas_to_tas(&self, eas_mps: f64) -> f64 {
        eas_mps / self.sigma.max(1e-4).sqrt()
    }

    #[inline]
    pub fn mach(&self, tas_mps: f64) -> f64 {
        tas_mps / self.speed_of_sound_mps.max(1.0)
    }

    #[inline]
    pub fn dynamic_pressure(&self, tas_mps: f64) -> f64 {
        0.5 * self.density_kgm3 * tas_mps * tas_mps
    }
}

/// Convective thermal or ridge-lift column used for glider and mountain soaring.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ThermalCell {
    pub center_north_m: f64,
    pub center_east_m: f64,
    pub radius_m: f64,
    pub base_alt_m: f64,
    pub top_alt_m: f64,
    pub peak_updraft_mps: f64,
}

impl ThermalCell {
    /// Computes vertical wind component in NED (negative = updraft).
    pub fn ned_vertical_wind(&self, ned_pos: DVec3) -> f64 {
        let alt_m = -ned_pos.z;
        if alt_m < self.base_alt_m || alt_m > self.top_alt_m {
            return 0.0;
        }
        let dn = ned_pos.x - self.center_north_m;
        let de = ned_pos.y - self.center_east_m;
        let r2 = dn * dn + de * de;
        let rad2 = self.radius_m * self.radius_m;
        if r2 > rad2 * 4.0 {
            return 0.0;
        }
        let radial = (-r2 / rad2).exp();
        let height_frac = ((alt_m - self.base_alt_m) / (self.top_alt_m - self.base_alt_m).max(1.0))
            .clamp(0.0, 1.0);
        let vertical_bell = (height_frac * std::f64::consts::PI).sin();
        -(self.peak_updraft_mps * radial * vertical_bell)
    }
}

/// Atmospheric wind profile with altitude shear, directional gusts, and thermal cells.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WindField {
    /// Surface wind direction FROM (degrees true).
    pub surface_from_deg: f64,
    /// Surface wind speed (m/s).
    pub surface_speed_mps: f64,
    /// Peak gust increment (m/s).
    pub gust_speed_mps: f64,
    /// Aloft wind direction FROM at 3,000 m AGL (degrees true).
    pub aloft_from_deg: f64,
    /// Aloft wind speed at 3,000 m AGL (m/s).
    pub aloft_speed_mps: f64,
    /// Seeded turbulence intensity `[0.0, 1.0]`.
    pub turbulence_intensity: f64,
    pub thermals: Vec<ThermalCell>,
}

impl Default for WindField {
    fn default() -> Self {
        Self {
            surface_from_deg: 270.0,
            surface_speed_mps: 3.5,
            gust_speed_mps: 1.0,
            aloft_from_deg: 290.0,
            aloft_speed_mps: 9.0,
            turbulence_intensity: 0.1,
            thermals: Vec::new(),
        }
    }
}

impl WindField {
    /// Returns steady + gust + thermal NED wind velocity vector at `ned_pos` and `time_s`.
    pub fn sample_ned(&self, ned_pos: DVec3, agl_m: f64, time_s: f64) -> DVec3 {
        let blend = (agl_m / 3000.0).clamp(0.0, 1.0);
        // Surface friction logarithmic boundary layer scaling in lowest 50 m
        let boundary = if agl_m < 50.0 {
            0.55 + 0.45 * (agl_m.max(0.0) / 50.0).sqrt()
        } else {
            1.0
        };

        let surf_rad = (self.surface_from_deg + 180.0).to_radians();
        let aloft_rad = (self.aloft_from_deg + 180.0).to_radians();

        let gust = if self.gust_speed_mps > 0.0 {
            self.gust_speed_mps
                * (0.5 + 0.5 * (0.47 * time_s + 0.003 * ned_pos.x).sin())
                * (0.7 + 0.3 * (1.13 * time_s + 0.002 * ned_pos.y).cos())
        } else {
            0.0
        };

        let v_surf = DVec3::new(surf_rad.cos(), surf_rad.sin(), 0.0)
            * ((self.surface_speed_mps + gust) * boundary);
        let v_aloft = DVec3::new(aloft_rad.cos(), aloft_rad.sin(), 0.0) * self.aloft_speed_mps;
        let mut wind = v_surf.lerp(v_aloft, blend);

        for thermal in &self.thermals {
            wind.z += thermal.ned_vertical_wind(ned_pos);
        }
        wind
    }
}

/// Deterministic first-order Dryden turbulence filter state.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DrydenTurbulence {
    state_vel: DVec3,
    state_omega: DVec3,
    seed: u64,
    step_count: u64,
}

impl DrydenTurbulence {
    pub fn new(seed: u64) -> Self {
        Self {
            state_vel: DVec3::ZERO,
            state_omega: DVec3::ZERO,
            seed,
            step_count: 0,
        }
    }

    /// Advances the continuous turbulence filter by `dt` at airspeed `tas_mps` and `intensity`.
    pub fn step(&mut self, dt: f64, tas_mps: f64, agl_m: f64, intensity: f64) -> (DVec3, DVec3) {
        self.step_count += 1;
        if intensity <= 1e-4 || dt <= 0.0 {
            self.state_vel = self.state_vel * 0.9;
            self.state_omega = self.state_omega * 0.9;
            return (self.state_vel, self.state_omega);
        }

        // Deterministic PRNG stepped sequentially per fixed simulation tick
        let mut rng = ChaCha8Rng::seed_from_u64(self.seed ^ self.step_count.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        use rand::Rng;
        let n1: f64 = rng.gen_range(-1.0..1.0);
        let n2: f64 = rng.gen_range(-1.0..1.0);
        let n3: f64 = rng.gen_range(-1.0..1.0);
        let n4: f64 = rng.gen_range(-1.0..1.0);

        let l_u = (agl_m.clamp(30.0, 533.0)) * 1.4;
        let v_eff = tas_mps.max(10.0);
        let tau = (l_u / v_eff).clamp(0.25, 4.0);
        let alpha = (dt / tau).clamp(0.0, 0.5);

        let sigma_u = 2.8 * intensity;
        let sigma_w = 1.6 * intensity;

        let target_v = DVec3::new(n1 * sigma_u, n2 * sigma_u, n3 * sigma_w);
        self.state_vel = self.state_vel + (target_v - self.state_vel) * alpha;

        let target_o = DVec3::new(n4 * 0.08 * intensity, n3 * 0.04 * intensity, n2 * 0.04 * intensity);
        self.state_omega = self.state_omega + (target_o - self.state_omega) * (alpha * 1.5).min(0.6);

        (self.state_vel, self.state_omega)
    }
}
