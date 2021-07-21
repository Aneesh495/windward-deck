//! Multi-region enroute terrain corridor (>180 km cross-country stitching), airspace shelves,
//! and minimum/preferred scenery quality profile definitions.

use crate::airports::AirportSpec;
use crate::terrain::{BiomeKind, SceneryWorld};
use serde::{Deserialize, Serialize};
use wd_math::{GeoPoint, LocalTangentFrame};
use wd_sim::{TerrainSample, TerrainSurfaceQuery};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AirspaceClass {
    ClassB,
    ClassC,
    ClassD,
    ClassE,
    RestrictedTraining,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AirspaceVolume {
    pub ident: String,
    pub class: AirspaceClass,
    pub center_north_m: f64,
    pub center_east_m: f64,
    pub radius_m: f64,
    pub floor_msl_m: f64,
    pub ceiling_msl_m: f64,
}

impl AirspaceVolume {
    pub fn contains_ned(&self, north_m: f64, east_m: f64, alt_msl_m: f64) -> bool {
        let dist = (north_m - self.center_north_m).hypot(east_m - self.center_east_m);
        dist <= self.radius_m && alt_msl_m >= self.floor_msl_m && alt_msl_m <= self.ceiling_msl_m
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardwareProfileTier {
    MinimumCpuSoftOrEntryGpu,
    PreferredHardwareGpu,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HardwareSpecRecommendation {
    pub tier: HardwareProfileTier,
    pub target_fps: u32,
    pub sim_tick_hz: u32,
    pub resolution: [u32; 2],
    pub shadow_map_size: u32,
    pub max_cached_tiles: usize,
    pub view_radius_m: i32,
    pub recommended_cpu: String,
    pub recommended_gpu: String,
    pub min_ram_gb: u32,
}

impl HardwareSpecRecommendation {
    pub fn published_profiles() -> Vec<Self> {
        vec![
            Self {
                tier: HardwareProfileTier::MinimumCpuSoftOrEntryGpu,
                target_fps: 30,
                sim_tick_hz: 120,
                resolution: [1280, 720],
                shadow_map_size: 1024,
                max_cached_tiles: 48,
                view_radius_m: 14_000,
                recommended_cpu: "4-core x86_64/ARM64 >= 2.4 GHz (SSE2 / NEON)".into(),
                recommended_gpu: "Integrated GPU with Vulkan 1.2 / Metal 2, or CPU wd-render-soft fallback".into(),
                min_ram_gb: 8,
            },
            Self {
                tier: HardwareProfileTier::PreferredHardwareGpu,
                target_fps: 60,
                sim_tick_hz: 120,
                resolution: [1920, 1080],
                shadow_map_size: 2048,
                max_cached_tiles: 96,
                view_radius_m: 24_000,
                recommended_cpu: "6+ core Apple M1/M2+ or Ryzen 5 / Core i5 >= 3.2 GHz".into(),
                recommended_gpu: "Discrete/Unified GPU (Apple Silicon Metal / Vulkan 1.3 >= 4 GB VRAM)".into(),
                min_ram_gb: 16,
            },
        ]
    }
}

/// Seamless multi-airport corridor projecting destination terminal plateaus into departure's WGS84
/// local tangent frame so long >150 km routes evaluate continuous terrain and runway surfaces.
#[derive(Debug, Clone)]
pub struct CorridorWorld {
    pub dep_world: SceneryWorld,
    pub dst_world: SceneryWorld,
    pub dep_frame: LocalTangentFrame,
    pub dst_center_ned_m: [f64; 2],
    pub corridor_length_m: f64,
    pub airspaces: Vec<AirspaceVolume>,
}

impl CorridorWorld {
    pub fn between_airports(dep: AirportSpec, dst: AirportSpec) -> Self {
        let dep_frame = dep.tangent_frame();
        let dst_ned = dep_frame.geo_to_ned(dst.datum);
        let len = dst_ned.x.hypot(dst_ned.y);

        let mut airspaces = vec![
            AirspaceVolume {
                ident: format!("{} Class D", dep.icao),
                class: AirspaceClass::ClassD,
                center_north_m: 0.0,
                center_east_m: 0.0,
                radius_m: 7400.0,
                floor_msl_m: dep.elevation_m,
                ceiling_msl_m: dep.elevation_m + 762.0,
            },
            AirspaceVolume {
                ident: format!("{} Class D", dst.icao),
                class: AirspaceClass::ClassD,
                center_north_m: dst_ned.x,
                center_east_m: dst_ned.y,
                radius_m: 7400.0,
                floor_msl_m: dst.elevation_m,
                ceiling_msl_m: dst.elevation_m + 762.0,
            },
        ];
        if matches!(dep.icao.as_str(), "KSQL" | "KPAE") {
            airspaces.push(AirspaceVolume {
                ident: format!("{} Terminal Mode C Veil", dep.icao),
                class: AirspaceClass::ClassB,
                center_north_m: 0.0,
                center_east_m: 0.0,
                radius_m: 18_500.0,
                floor_msl_m: dep.elevation_m + 914.0,
                ceiling_msl_m: 3048.0,
            });
        }

        Self {
            dep_world: SceneryWorld::for_airport(dep),
            dst_world: SceneryWorld::for_airport(dst),
            dep_frame,
            dst_center_ned_m: [dst_ned.x, dst_ned.y],
            corridor_length_m: len,
            airspaces,
        }
    }

    pub fn active_airspaces_at(&self, north_m: f64, east_m: f64, alt_msl_m: f64) -> Vec<&AirspaceVolume> {
        self.airspaces
            .iter()
            .filter(|a| a.contains_ned(north_m, east_m, alt_msl_m))
            .collect()
    }

    /// Blends smoothly between departure region relief and destination region relief along corridor axis
    /// with exact terminal plateaus inside 12 km of either airport.
    pub fn sample_corridor_elevation_and_biome(&self, north_m: f64, east_m: f64) -> (f64, BiomeKind, bool) {
        let d_dep = north_m.hypot(east_m);
        let d_dst = (north_m - self.dst_center_ned_m[0]).hypot(east_m - self.dst_center_ned_m[1]);

        if d_dst < 10_000.0 || d_dst < d_dep * 0.25 {
            let local_n = north_m - self.dst_center_ned_m[0];
            let local_e = east_m - self.dst_center_ned_m[1];
            let sample = self.dst_world.sample_ned(local_n, local_e);
            let (_, biome, _, _) = self.dst_world.sample_elevation_and_biome(local_n, local_e);
            return (sample.elevation_m, biome, sample.on_prepared_surface);
        }

        let dep_s = self.dep_world.sample_ned(north_m, east_m);
        let (dep_h, dep_b, _, _) = self.dep_world.sample_elevation_and_biome(north_m, east_m);
        if self.corridor_length_m < 1000.0 || d_dep < 10_000.0 {
            return (dep_h, dep_b, dep_s.on_prepared_surface);
        }

        // Smooth Hermite blend weight t across mid-corridor
        let ux = self.dst_center_ned_m[0] / self.corridor_length_m;
        let uy = self.dst_center_ned_m[1] / self.corridor_length_m;
        let proj = (north_m * ux + east_m * uy) / self.corridor_length_m;
        let t = ((proj - 0.20) / 0.60).clamp(0.0, 1.0);
        let smooth_t = t * t * (3.0 - 2.0 * t);

        let local_n = north_m - self.dst_center_ned_m[0];
        let local_e = east_m - self.dst_center_ned_m[1];
        let (dst_h, dst_b, _, _) = self.dst_world.sample_elevation_and_biome(local_n, local_e);

        let elev = dep_h * (1.0 - smooth_t) + dst_h * smooth_t;
        let biome = if smooth_t < 0.5 { dep_b } else { dst_b };
        (elev, biome, dep_s.on_prepared_surface)
    }

    pub fn geo_at_ned(&self, north_m: f64, east_m: f64, alt_msl_m: f64) -> GeoPoint {
        self.dep_frame
            .ned_to_geo(wd_math::DVec3::new(north_m, east_m, -alt_msl_m))
    }
}

impl TerrainSurfaceQuery for CorridorWorld {
    fn sample_ned(&self, north_m: f64, east_m: f64) -> TerrainSample {
        let (elev, _biome, prep) = self.sample_corridor_elevation_and_biome(north_m, east_m);
        let eps = 3.0;
        let (hn, _, _) = self.sample_corridor_elevation_and_biome(north_m + eps, east_m);
        let (he, _, _) = self.sample_corridor_elevation_and_biome(north_m, east_m + eps);
        let dn = (hn - elev) / eps;
        let de = (he - elev) / eps;
        let normal = wd_math::DVec3::new(dn, de, -1.0).normalized();
        TerrainSample {
            elevation_m: elev,
            normal_ned: normal,
            on_prepared_surface: prep,
            friction_scale: if prep { 1.0 } else { 0.72 },
            is_water: elev <= 0.1,
        }
    }
}
