//! Orographic slope/ridge lift solver, lee-side mountain wave rotors, and biome-driven thermals.

use serde::{Deserialize, Serialize};
use wd_math::DVec3;
use wd_scenery::{BiomeKind, SceneryWorld};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SoaringLiftSample {
    pub ridge_updraft_mps: f64,
    pub mountain_wave_mps: f64,
    pub thermal_updraft_mps: f64,
    pub total_vertical_air_mps: f64,
}

/// Evaluates local vertical airmass velocity (positive UP in m/s) from terrain slope,
/// wind velocity, solar heating angle, and biome albedo.
pub fn sample_soaring_vertical_velocity(
    world: &SceneryWorld,
    pos_ned_m: DVec3,
    horiz_wind_ned: DVec3,
    agl_m: f64,
    sun_elevation_deg: f32,
    cloud_coverage: f32,
) -> SoaringLiftSample {
    let eps = 25.0;
    let (h0, biome, _, _) = world.sample_elevation_and_biome(pos_ned_m.x, pos_ned_m.y);
    let (hn, _, _, _) = world.sample_elevation_and_biome(pos_ned_m.x + eps, pos_ned_m.y);
    let (he, _, _, _) = world.sample_elevation_and_biome(pos_ned_m.x, pos_ned_m.y + eps);

    let dh_dn = (hn - h0) / eps;
    let dh_de = (he - h0) / eps;

    // Wind blowing uphill against positive slope forces upward deflection w = V_horiz . grad(h)
    let raw_slope_w = horiz_wind_ned.x * dh_dn + horiz_wind_ned.y * dh_de;
    let ridge_decay = (-agl_m / 650.0).exp();
    let ridge_updraft = (raw_slope_w * ridge_decay).clamp(-6.5, 9.5);

    // Mountain lee wave harmonic above significant terrain relief (> 600 m) with wind > 8 m/s
    let wind_spd = horiz_wind_ned.x.hypot(horiz_wind_ned.y);
    let mountain_wave = if h0 > 400.0 && wind_spd > 8.0 && agl_m > 120.0 {
        let wave_len_m = 4200.0;
        let phase = ((pos_ned_m.x * horiz_wind_ned.x + pos_ned_m.y * horiz_wind_ned.y)
            / (wind_spd * wave_len_m))
            * std::f64::consts::TAU;
        let height_envelope = (agl_m / 300.0).clamp(0.0, 1.0) * (-(agl_m - 1200.0).abs() / 2400.0).exp();
        phase.sin() * (wind_spd * 0.22).min(5.5) * height_envelope
    } else {
        0.0
    };

    // Convective thermals over land surfaces with solar heating
    let sun_factor = ((sun_elevation_deg as f64 - 8.0) / 38.0).clamp(0.0, 1.0)
        * (1.0 - cloud_coverage as f64 * 0.65);
    let biome_heat = match biome {
        BiomeKind::RedRockMesa | BiomeKind::UrbanGrid | BiomeKind::RunwayAsphalt => 1.35,
        BiomeKind::Grassland | BiomeKind::ForestSlope | BiomeKind::RunwayTurf => 0.95,
        BiomeKind::AlpineRock | BiomeKind::SandBeach | BiomeKind::HelipadConcrete => 0.75,
        BiomeKind::GlacierSnow | BiomeKind::Water => 0.05,
    };
    let cell_n = (pos_ned_m.x / 1800.0).sin();
    let cell_e = (pos_ned_m.y / 1800.0).cos();
    let cell_core = (cell_n * cell_e).clamp(-0.4, 1.0);
    let alt_bell = (agl_m / 180.0).clamp(0.0, 1.0) * (1.0 - (agl_m / 2800.0).clamp(0.0, 1.0));
    let thermal = (cell_core * 3.8 * sun_factor * biome_heat * alt_bell).clamp(-1.8, 5.2);

    SoaringLiftSample {
        ridge_updraft_mps: ridge_updraft,
        mountain_wave_mps: mountain_wave,
        thermal_updraft_mps: thermal,
        total_vertical_air_mps: ridge_updraft + mountain_wave + thermal,
    }
}
