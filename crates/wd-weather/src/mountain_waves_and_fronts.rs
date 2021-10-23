//! Orographic Mountain Wave amplitude, lee-rotor turbulence severity, barometric frontal boundary
//! gradients, and convective cell weather radar reflectivity (dBZ) estimator.

use serde::{Deserialize, Serialize};
use wd_math::{DVec3, M_TO_FT, MPS_TO_KT};
use wd_scenery::{RegionId, SceneryWorld};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MountainWaveSeverity {
    Negligible,
    LightWave,
    ModerateWaveAndRotor,
    SevereMountainWave,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MountainWaveSample {
    pub ridge_crosswind_kt: f64,
    pub wave_vertical_velocity_mps: f64,
    pub rotor_turbulence_index: f64,
    pub severity: MountainWaveSeverity,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadarWeatherCell {
    pub cell_id: String,
    pub offset_north_m: f64,
    pub offset_east_m: f64,
    pub radius_m: f64,
    pub top_alt_ft: f64,
    pub peak_dbz: f64,
}

/// Evaluates standing mountain-wave vertical lift/sink and sub-crest rotor shear downwind of ridges.
pub fn sample_mountain_wave_field(
    region: RegionId,
    pos_ned_m: DVec3,
    ridge_perpendicular_wind_kt: f64,
    world: &SceneryWorld,
) -> MountainWaveSample {
    let base_terr_m = world.elevation_at(pos_ned_m.x, pos_ned_m.y);
    let agl_m = (-pos_ned_m.z - base_terr_m).max(0.0);

    let orographic_factor = match region {
        RegionId::RockyMountainAlpine | RegionId::AlaskaFjord => 1.0,
        RegionId::PacificNorthwest | RegionId::SouthwestMesa => 0.65,
        _ => 0.20,
    };
    let xw = ridge_perpendicular_wind_kt.max(0.0);
    if xw < 14.0 || orographic_factor < 0.25 {
        return MountainWaveSample {
            ridge_crosswind_kt: xw,
            wave_vertical_velocity_mps: 0.0,
            rotor_turbulence_index: 0.05,
            severity: MountainWaveSeverity::Negligible,
        };
    }

    // Trapped lee wavelength (~8.5 km) harmonic vertical wave modulated by altitude envelope
    let wavelength_m = 8500.0;
    let phase = (pos_ned_m.x * 0.8 + pos_ned_m.y * 0.6) / wavelength_m * std::f64::consts::TAU;
    let amp = ((xw - 12.0) * 0.16 * orographic_factor).clamp(0.5, 9.5);
    let alt_mod = (1.0 - (agl_m / 6500.0)).clamp(0.15, 1.0);
    let w_mps = phase.sin() * amp * alt_mod;

    // Lee-rotor zone exists near crest altitude +-600m under wave crests
    let rotor_zone = if agl_m < 1400.0 { 1.0 - (agl_m / 1400.0) } else { 0.1 };
    let rotor_idx = ((xw / 45.0) * orographic_factor * rotor_zone).clamp(0.0, 1.0);

    let severity = if xw >= 36.0 && orographic_factor >= 0.9 {
        MountainWaveSeverity::SevereMountainWave
    } else if xw >= 24.0 && orographic_factor >= 0.6 {
        MountainWaveSeverity::ModerateWaveAndRotor
    } else {
        MountainWaveSeverity::LightWave
    };

    MountainWaveSample {
        ridge_crosswind_kt: xw,
        wave_vertical_velocity_mps: w_mps,
        rotor_turbulence_index: rotor_idx,
        severity,
    }
}

/// Synthesizes regional convective precipitation reflectivity cores (dBZ) from wind/precipitation energy.
pub fn build_radar_weather_cells(region: RegionId, rain_intensity: f64) -> Vec<RadarWeatherCell> {
    if rain_intensity < 0.10 {
        return Vec::new();
    }
    let scale = rain_intensity.clamp(0.1, 1.0);
    vec![
        RadarWeatherCell {
            cell_id: format!("CELL-{:?}-ALPHA", region),
            offset_north_m: 14_500.0,
            offset_east_m: 8_200.0,
            radius_m: 4_800.0,
            top_alt_ft: 22_000.0 + scale * 16_000.0,
            peak_dbz: 28.0 + scale * 26.0,
        },
        RadarWeatherCell {
            cell_id: format!("CELL-{:?}-BRAVO", region),
            offset_north_m: -19_000.0,
            offset_east_m: -11_500.0,
            radius_m: 6_200.0,
            top_alt_ft: 18_000.0 + scale * 14_000.0,
            peak_dbz: 24.0 + scale * 22.0,
        },
    ]
}

/// Evaluates radar reflectivity (dBZ) along a horizontal query coordinate using Gaussian storm cores.
pub fn sample_radar_dbz_at(cells: &[RadarWeatherCell], pos_ned_m: DVec3) -> f64 {
    let alt_ft = (-pos_ned_m.z) * M_TO_FT;
    let mut max_dbz = 0.0_f64;
    for c in cells {
        if alt_ft > c.top_alt_ft {
            continue;
        }
        let d = (pos_ned_m.x - c.offset_north_m).hypot(pos_ned_m.y - c.offset_east_m);
        let sigma = (c.radius_m * 0.55).max(500.0);
        let dbz = c.peak_dbz * (-0.5 * (d / sigma).powi(2)).exp();
        max_dbz = max_dbz.max(dbz);
    }
    let _ = MPS_TO_KT;
    max_dbz
}
