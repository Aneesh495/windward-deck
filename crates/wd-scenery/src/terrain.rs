//! Region-calibrated elevation fields, runway apron blending, biomes, and OSM-derived detail.

use crate::airports::{AirportSpec, RegionId, SurfaceKind};
use serde::{Deserialize, Serialize};
use wd_math::DVec3;
use wd_sim::{TerrainSample, TerrainSurfaceQuery};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BiomeKind {
    Water,
    SandBeach,
    Grassland,
    ForestSlope,
    RedRockMesa,
    AlpineRock,
    GlacierSnow,
    UrbanGrid,
    RunwayAsphalt,
    RunwayTurf,
    HelipadConcrete,
}

impl BiomeKind {
    pub fn base_rgb(self) -> [f32; 3] {
        match self {
            Self::Water => [0.09, 0.25, 0.42],
            Self::SandBeach => [0.76, 0.70, 0.54],
            Self::Grassland => [0.24, 0.44, 0.21],
            Self::ForestSlope => [0.14, 0.28, 0.14],
            Self::RedRockMesa => [0.68, 0.34, 0.20],
            Self::AlpineRock => [0.44, 0.45, 0.48],
            Self::GlacierSnow => [0.88, 0.92, 0.96],
            Self::UrbanGrid => [0.36, 0.37, 0.39],
            Self::RunwayAsphalt => [0.15, 0.16, 0.18],
            Self::RunwayTurf => [0.22, 0.40, 0.18],
            Self::HelipadConcrete => [0.48, 0.50, 0.52],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmRoadSegment {
    pub name: String,
    pub start_north_m: f32,
    pub start_east_m: f32,
    pub end_north_m: f32,
    pub end_east_m: f32,
    pub width_m: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmBuildingBlock {
    pub north_m: f32,
    pub east_m: f32,
    pub elevation_m: f32,
    pub half_w_m: f32,
    pub half_d_m: f32,
    pub height_m: f32,
    pub color: [f32; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneryProvenance {
    pub region_name: String,
    pub airport_icao: String,
    pub elevation_source: String,
    pub vector_detail_source: String,
    pub license: String,
    pub redistributable: bool,
}

#[derive(Debug, Clone)]
pub struct SceneryWorld {
    pub airport: AirportSpec,
    pub roads: Vec<OsmRoadSegment>,
    pub buildings: Vec<OsmBuildingBlock>,
    pub provenance: SceneryProvenance,
}

impl SceneryWorld {
    pub fn for_airport(airport: AirportSpec) -> Self {
        let mut world = Self {
            airport: airport.clone(),
            roads: Vec::new(),
            buildings: Vec::new(),
            provenance: SceneryProvenance {
                region_name: airport.region.display_name().into(),
                airport_icao: airport.icao.clone(),
                elevation_source: format!(
                    "Windward Deck calibrated DEM synthesis anchored to {} datum ({:.1} m MSL)",
                    airport.icao, airport.elevation_m
                ),
                vector_detail_source: "OpenStreetMap ODbL-compatible synthetic urban/road/coastline fixtures".into(),
                license: "MIT / ODbL-compatible fixture".into(),
                redistributable: true,
            },
        };
        world.generate_osm_detail();
        world
    }

    fn generate_osm_detail(&mut self) {
        // Generate airport terminal/hangar buildings and nearby city blocks clear of runways
        let base_elev = self.airport.elevation_m as f32;
        for stand in &self.airport.parking_stands {
            self.buildings.push(OsmBuildingBlock {
                north_m: (stand.north_m + 36.0) as f32,
                east_m: (stand.east_m + 32.0) as f32,
                elevation_m: base_elev,
                half_w_m: 18.0,
                half_d_m: 14.0,
                height_m: 9.5,
                color: [0.76, 0.78, 0.82],
            });
        }

        // Control tower block
        self.buildings.push(OsmBuildingBlock {
            north_m: self.airport.tower_ned_m.x as f32,
            east_m: self.airport.tower_ned_m.y as f32,
            elevation_m: base_elev,
            half_w_m: 6.5,
            half_d_m: 6.5,
            height_m: 28.0,
            color: [0.70, 0.74, 0.78],
        });

        // Nearby city / harbor district grid 1.8 km - 4.2 km from runway
        let seed_hash = self.airport.icao.bytes().fold(17u64, |acc, b| acc * 31 + b as u64);
        let (city_n_off, city_e_off) = match self.airport.region {
            RegionId::PacificNorthwest => (-1800.0, 2200.0),
            RegionId::SanFranciscoBay => (1500.0, -2100.0),
            RegionId::RockyMountainAlpine => (2400.0, 800.0),
            RegionId::NewEnglandIsland => (2100.0, -1400.0),
            RegionId::SouthwestMesa => (2200.0, 1900.0),
            RegionId::AlaskaFjord => (-1400.0, 2600.0),
        };

        for gx in -3..=3 {
            for gy in -3..=3 {
                let n = city_n_off + gx as f64 * 260.0;
                let e = city_e_off + gy as f64 * 260.0;
                // Keep clear of all runways
                if self.airport.runways.iter().any(|r| r.contains_point(n, e, 350.0)) {
                    continue;
                }
                let h = self.elevation_at(n, e);
                if h <= 0.8 {
                    continue;
                }
                let idx_hash = (seed_hash ^ ((gx + 10) as u64 * 73 + (gy + 10) as u64 * 139)) % 100;
                let height_m = 10.0 + (idx_hash as f32) * 0.48;
                self.buildings.push(OsmBuildingBlock {
                    north_m: n as f32,
                    east_m: e as f32,
                    elevation_m: h as f32,
                    half_w_m: 34.0,
                    half_d_m: 34.0,
                    height_m,
                    color: if idx_hash % 3 == 0 {
                        [0.54, 0.57, 0.62]
                    } else {
                        [0.64, 0.62, 0.59]
                    },
                });
            }
        }

        // Arterial OSM road segments around the airport and city grid
        for i in -3..=3 {
            let offset = i as f32 * 520.0;
            self.roads.push(OsmRoadSegment {
                name: format!("OSM-Arterial-N{}", i + 4),
                start_north_m: city_n_off as f32 + offset,
                start_east_m: city_e_off as f32 - 900.0,
                end_north_m: city_n_off as f32 + offset,
                end_east_m: city_e_off as f32 + 900.0,
                width_m: 14.0,
            });
            self.roads.push(OsmRoadSegment {
                name: format!("OSM-Arterial-E{}", i + 4),
                start_north_m: city_n_off as f32 - 900.0,
                start_east_m: city_e_off as f32 + offset,
                end_north_m: city_n_off as f32 + 900.0,
                end_east_m: city_e_off as f32 + offset,
                width_m: 14.0,
            });
        }
    }

    /// Evaluates natural + airport-blended terrain elevation (meters MSL) and surface biome.
    pub fn sample_elevation_and_biome(&self, north_m: f64, east_m: f64) -> (f64, BiomeKind, bool, f64) {
        let mut elev = self.natural_elevation(north_m, east_m);
        let mut biome = self.natural_biome(north_m, east_m, elev);
        let mut prepared = false;
        let mut friction_scale = 1.8;

        // Smooth Hermite airport plateau flattening across movement areas (runways, aprons, helipads)
        let r_airport = north_m.hypot(east_m);
        let plateau_blend = smoothstep(2350.0, 1250.0, r_airport);
        elev = elev * (1.0 - plateau_blend) + self.airport.elevation_m * plateau_blend;

        // Exact runway & helipad & parking stand surface semantics
        for rwy in &self.airport.runways {
            if rwy.contains_point(north_m, east_m, 0.0) {
                elev = rwy.elevation_m;
                prepared = true;
                friction_scale = rwy.surface.friction_scale();
                biome = match rwy.surface {
                    SurfaceKind::Turf => BiomeKind::RunwayTurf,
                    _ => BiomeKind::RunwayAsphalt,
                };
                return (elev, biome, prepared, friction_scale);
            }
            if rwy.contains_point(north_m, east_m, 95.0) {
                elev = rwy.elevation_m;
                friction_scale = 1.65;
            }
        }

        for pad in &self.airport.helipads {
            let d = (north_m - pad.north_m).hypot(east_m - pad.east_m);
            if d <= pad.radius_m {
                return (pad.elevation_m, BiomeKind::HelipadConcrete, true, 0.96);
            }
        }

        for stand in &self.airport.parking_stands {
            let d = (north_m - stand.north_m).hypot(east_m - stand.east_m);
            if d <= 38.0 {
                return (stand.elevation_m, BiomeKind::RunwayAsphalt, true, 1.0);
            }
        }

        if elev <= 0.15 {
            biome = BiomeKind::Water;
            friction_scale = 4.5;
        }
        (elev, biome, prepared, friction_scale)
    }

    pub fn elevation_at(&self, north_m: f64, east_m: f64) -> f64 {
        self.sample_elevation_and_biome(north_m, east_m).0
    }

    fn natural_elevation(&self, n: f64, e: f64) -> f64 {
        let base = self.airport.elevation_m;
        let fbm = fbm_2d(n * 0.00022, e * 0.00022, 4);
        match self.airport.region {
            RegionId::PacificNorthwest => {
                // Puget Sound water west (-east), Cascade foothills rising east (+east)
                if e < -2800.0 {
                    let shore = smoothstep(-2800.0, -4500.0, e);
                    base * (1.0 - shore) + (-4.0) * shore
                } else {
                    let mountain = smoothstep(2500.0, 14_000.0, e) * (720.0 + 420.0 * fbm);
                    base + mountain + 85.0 * fbm
                }
            }
            RegionId::SanFranciscoBay => {
                // Bay water to the east, coastal ridge to the west
                if e > 1600.0 {
                    let bay = smoothstep(1600.0, 2800.0, e);
                    base * (1.0 - bay)
                } else {
                    let hills = smoothstep(-1400.0, -7500.0, e) * (540.0 + 210.0 * fbm);
                    (base + hills + 45.0 * fbm).max(0.0)
                }
            }
            RegionId::RockyMountainAlpine => {
                // Deep Roaring Fork valley corridor along NNW-SSE, steep peaks either side
                let across = (e * 0.92 + n * 0.39).abs();
                let walls = smoothstep(1100.0, 6200.0, across) * (1250.0 + 480.0 * fbm);
                base + walls + 90.0 * fbm
            }
            RegionId::NewEnglandIsland => {
                // Flat coastal island surrounded by Atlantic Ocean past ~5 km
                let r = (n * 0.9).hypot(e * 0.75);
                let ocean = smoothstep(4200.0, 6200.0, r);
                (base + 18.0 * fbm) * (1.0 - ocean)
            }
            RegionId::SouthwestMesa => {
                // Tabletop airport mesa dropping into Oak Creek red-rock canyons & sandstone buttes
                let r = n.hypot(e);
                let drop = smoothstep(1200.0, 2800.0, r) * (-290.0);
                let buttes = smoothstep(4500.0, 9000.0, r) * (380.0 * (0.5 + fbm).max(0.0));
                base + drop + buttes + 42.0 * fbm
            }
            RegionId::AlaskaFjord => {
                // Gastineau Channel water south (-north), steep glacial peaks north (+north)
                if n < -1500.0 {
                    let channel = smoothstep(-1500.0, -3200.0, n);
                    base * (1.0 - channel)
                } else {
                    let peaks = smoothstep(1600.0, 8500.0, n) * (1180.0 + 520.0 * fbm);
                    base + peaks + 70.0 * fbm
                }
            }
        }
    }

    fn natural_biome(&self, _n: f64, _e: f64, elev_m: f64) -> BiomeKind {
        if elev_m <= 0.15 {
            return BiomeKind::Water;
        }
        match self.airport.region {
            RegionId::PacificNorthwest => {
                if elev_m < 8.0 {
                    BiomeKind::SandBeach
                } else if elev_m < 420.0 {
                    BiomeKind::Grassland
                } else if elev_m < 1100.0 {
                    BiomeKind::ForestSlope
                } else {
                    BiomeKind::GlacierSnow
                }
            }
            RegionId::SanFranciscoBay => {
                if elev_m < 4.0 {
                    BiomeKind::SandBeach
                } else if elev_m < 240.0 {
                    BiomeKind::Grassland
                } else {
                    BiomeKind::ForestSlope
                }
            }
            RegionId::RockyMountainAlpine => {
                if elev_m < 2600.0 {
                    BiomeKind::ForestSlope
                } else if elev_m < 3250.0 {
                    BiomeKind::AlpineRock
                } else {
                    BiomeKind::GlacierSnow
                }
            }
            RegionId::NewEnglandIsland => {
                if elev_m < 4.5 {
                    BiomeKind::SandBeach
                } else {
                    BiomeKind::Grassland
                }
            }
            RegionId::SouthwestMesa => {
                if elev_m < 1380.0 {
                    BiomeKind::RedRockMesa
                } else {
                    BiomeKind::SandBeach
                }
            }
            RegionId::AlaskaFjord => {
                if elev_m < 220.0 {
                    BiomeKind::ForestSlope
                } else if elev_m < 680.0 {
                    BiomeKind::AlpineRock
                } else {
                    BiomeKind::GlacierSnow
                }
            }
        }
    }
}

impl TerrainSurfaceQuery for SceneryWorld {
    fn sample_ned(&self, north_m: f64, east_m: f64) -> TerrainSample {
        let (elev, biome, prepared, friction_scale) = self.sample_elevation_and_biome(north_m, east_m);
        let eps = 2.0;
        let hn = self.elevation_at(north_m + eps, east_m);
        let hs = self.elevation_at(north_m - eps, east_m);
        let he = self.elevation_at(north_m, east_m + eps);
        let hw = self.elevation_at(north_m, east_m - eps);
        let dz_dn = (hn - hs) / (2.0 * eps);
        let dz_de = (he - hw) / (2.0 * eps);
        // Upward normal in NED coordinates: (-dz/dn, -dz/de, -1) normalized?
        // Wait: alt = -z_ned. Surface z_ned(n,e) = -h(n,e). Gradient of (z_ned + h(n,e) = 0) is (dh/dn, dh/de, 1) downward,
        // so upward normal in NED is (dz_dn, dz_de, -1.0)? Let's verify:
        // If slope goes UP toward North (hn > hs, dz_dn > 0), the upward normal tilts SOUTH (-North -> negative X) and UP (-Z)!
        // Tangent North vector = (1, 0, -dz_dn). Tangent East vector = (0, 1, -dz_de).
        // Upward normal = East x North = (0, 1, -dz_de) x (1, 0, -dz_dn) = (dz_dn, dz_de, -1)Wait:
        // (0*(-dz_dn) - (-dz_de)*0) = 0? No!
        // East x North:
        // x: 1*(-dz_dn) - (-dz_de)*0 = -dz_dn!
        // y: (-dz_de)*1 - 0*(-dz_dn) = -dz_de!
        // z: 0*0 - 1*1 = -1!
        // Check: dot(UpwardNormal, TangentNorth) = (-dz_dn)*1 + (-dz_de)*0 + (-1)*(-dz_dn) = 0!
        // Exact! Upward normal in NED is (-dz_dn, -dz_de, -1.0).normalized()!
        let normal_ned = DVec3::new(-dz_dn, -dz_de, -1.0).normalized();

        TerrainSample {
            elevation_m: elev,
            normal_ned,
            friction_scale,
            on_prepared_surface: prepared,
            is_water: biome == BiomeKind::Water,
        }
    }
}

#[inline]
fn smoothstep(edge0: f64, edge1: f64, x: f64) -> f64 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn hash2(ix: i64, iy: i64) -> f64 {
    let mut x = (ix.wrapping_mul(374_761_393) ^ iy.wrapping_mul(668_265_263)) as u64;
    x = (x ^ (x >> 13)).wrapping_mul(1_274_126_177);
    x ^= x >> 16;
    (x & 0xFFFF) as f64 / 65535.0
}

fn value_noise_2d(x: f64, y: f64) -> f64 {
    let ix = x.floor() as i64;
    let iy = y.floor() as i64;
    let fx = x - ix as f64;
    let fy = y - iy as f64;
    let ux = fx * fx * (3.0 - 2.0 * fx);
    let uy = fy * fy * (3.0 - 2.0 * fy);
    let a = hash2(ix, iy);
    let b = hash2(ix + 1, iy);
    let c = hash2(ix, iy + 1);
    let d = hash2(ix + 1, iy + 1);
    let v0 = a + ux * (b - a);
    let v1 = c + ux * (d - c);
    (v0 + uy * (v1 - v0)) * 2.0 - 1.0
}

fn fbm_2d(x: f64, y: f64, octaves: u32) -> f64 {
    let mut sum = 0.0;
    let mut amp = 0.55;
    let mut freq = 1.0;
    for _ in 0..octaves {
        sum += amp * value_noise_2d(x * freq, y * freq);
        freq *= 2.07;
        amp *= 0.48;
    }
    sum
}
