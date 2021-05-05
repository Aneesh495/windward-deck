//! Multiresolution terrain tile streaming with bounded LRU cache, seam checks, and origin rebase.

use crate::terrain::SceneryWorld;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::time::Instant;
use wd_math::{DVec3, RebaseFrame};

pub const TILE_GRID_N: usize = 25; // 25x25 vertices per tile (24x24 quads)
pub const BASE_LOD0_SIZE_M: f64 = 16_384.0;
pub const MAX_LOD: u8 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct TileKey {
    pub lod: u8,
    pub ix: i32,
    pub iy: i32,
}

impl TileKey {
    pub fn tile_size_m(self) -> f64 {
        BASE_LOD0_SIZE_M / (1 << self.lod) as f64
    }

    pub fn bounds_ned(self) -> (f64, f64, f64, f64) {
        let s = self.tile_size_m();
        let n0 = self.ix as f64 * s;
        let e0 = self.iy as f64 * s;
        (n0, e0, n0 + s, e0 + s)
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TileMeshVertex {
    /// Absolute NED-derived elevation-space vertex relative to tile corner or rebased at draw time.
    pub north_m: f32,
    pub elev_m: f32,
    pub east_m: f32,
    pub normal_yup: [f32; 3],
    pub color: [f32; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TerrainTile {
    pub key: TileKey,
    pub vertices: Vec<TileMeshVertex>,
    pub indices: Vec<u32>,
    pub byte_size: usize,
    pub build_time_ms: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct StreamingBudget {
    pub max_cached_tiles: usize,
    pub max_cache_bytes: usize,
    pub max_tile_builds_per_update: usize,
    pub view_radius_m: i32,
}

impl Default for StreamingBudget {
    fn default() -> Self {
        Self {
            max_cached_tiles: 96,
            max_cache_bytes: 64 * 1024 * 1024,
            max_tile_builds_per_update: 4,
            view_radius_m: 28_000,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StreamingTelemetry {
    pub resident_tiles: usize,
    pub cache_bytes: usize,
    pub active_tiles: usize,
    pub cache_hits: u64,
    pub cache_misses: u64,
    pub evictions: u64,
    pub unloaded_fallback_queries: u64,
    pub worst_tile_build_ms: f64,
    pub last_update_ms: f64,
    pub rebase_count: u64,
    pub max_seam_mismatch_m: f64,
}

impl Default for StreamingTelemetry {
    fn default() -> Self {
        Self {
            resident_tiles: 0,
            cache_bytes: 0,
            active_tiles: 0,
            cache_hits: 0,
            cache_misses: 0,
            evictions: 0,
            unloaded_fallback_queries: 0,
            worst_tile_build_ms: 0.0,
            last_update_ms: 0.0,
            rebase_count: 0,
            max_seam_mismatch_m: 0.0,
        }
    }
}

pub struct TerrainStreamer {
    pub budget: StreamingBudget,
    pub rebase: RebaseFrame,
    pub telemetry: StreamingTelemetry,
    cache: HashMap<TileKey, TerrainTile>,
    lru: VecDeque<TileKey>,
    active_keys: Vec<TileKey>,
    total_bytes: usize,
}

impl TerrainStreamer {
    pub fn new(budget: StreamingBudget) -> Self {
        Self {
            budget,
            rebase: RebaseFrame::default(),
            telemetry: StreamingTelemetry::default(),
            cache: HashMap::new(),
            lru: VecDeque::new(),
            active_keys: Vec::new(),
            total_bytes: 0,
        }
    }

    pub fn update_around(&mut self, world: &SceneryWorld, pos_ned: DVec3) -> &[TileKey] {
        let t0 = Instant::now();
        self.rebase.update_for_position(pos_ned);
        self.telemetry.rebase_count = self.rebase.rebase_count;

        let desired = self.desired_keys(pos_ned);
        let mut built_this_step = 0usize;
        let mut resolved = Vec::with_capacity(desired.len());

        for key in desired {
            if self.cache.contains_key(&key) {
                self.telemetry.cache_hits += 1;
                self.touch_lru(key);
                resolved.push(key);
            } else if built_this_step < self.budget.max_tile_builds_per_update {
                let tile = build_tile(world, key);
                self.telemetry.cache_misses += 1;
                if tile.build_time_ms > self.telemetry.worst_tile_build_ms {
                    self.telemetry.worst_tile_build_ms = tile.build_time_ms;
                }
                self.insert_tile(tile);
                built_this_step += 1;
                resolved.push(key);
            } else {
                // Degraded unloaded area: fall back to coarser LOD if cached, else count fallback
                if let Some(parent) = self.find_cached_parent(key) {
                    resolved.push(parent);
                } else {
                    self.telemetry.unloaded_fallback_queries += 1;
                }
            }
        }

        self.active_keys = resolved;
        self.telemetry.resident_tiles = self.cache.len();
        self.telemetry.cache_bytes = self.total_bytes;
        self.telemetry.active_tiles = self.active_keys.len();
        self.telemetry.last_update_ms = t0.elapsed().as_secs_f64() * 1000.0;
        &self.active_keys
    }

    /// Forces immediate load of all desired tiles (useful for initial scene readiness & deterministic verification).
    pub fn preload_around(&mut self, world: &SceneryWorld, pos_ned: DVec3) {
        let saved_cap = self.budget.max_tile_builds_per_update;
        self.budget.max_tile_builds_per_update = 256;
        self.update_around(world, pos_ned);
        self.budget.max_tile_builds_per_update = saved_cap;
    }

    pub fn active_tiles(&self) -> Vec<&TerrainTile> {
        self.active_keys
            .iter()
            .filter_map(|k| self.cache.get(k))
            .collect()
    }

    /// Queries elevation from resident tile cache if loaded, otherwise falls back to direct world synthesis.
    pub fn query_loaded_or_fallback(&mut self, world: &SceneryWorld, north_m: f64, east_m: f64) -> f64 {
        for lod in (0..=MAX_LOD).rev() {
            let s = BASE_LOD0_SIZE_M / (1 << lod) as f64;
            let key = TileKey {
                lod,
                ix: (north_m / s).floor() as i32,
                iy: (east_m / s).floor() as i32,
            };
            if let Some(tile) = self.cache.get(&key) {
                return sample_tile_bilinear(tile, north_m, east_m);
            }
        }
        self.telemetry.unloaded_fallback_queries += 1;
        world.elevation_at(north_m, east_m)
    }

    /// Verifies elevation continuity across shared edges of adjacent cached tiles of the same LOD.
    pub fn audit_seam_continuity(&mut self) -> f64 {
        let mut max_err = 0.0_f64;
        for (key, tile) in &self.cache {
            let east_neighbor = TileKey {
                lod: key.lod,
                ix: key.ix,
                iy: key.iy + 1,
            };
            if let Some(nb) = self.cache.get(&east_neighbor) {
                for r in 0..TILE_GRID_N {
                    let v_a = tile.vertices[r * TILE_GRID_N + (TILE_GRID_N - 1)];
                    let v_b = nb.vertices[r * TILE_GRID_N];
                    let err = (v_a.elev_m as f64 - v_b.elev_m as f64).abs();
                    if err > max_err {
                        max_err = err;
                    }
                }
            }
            let north_neighbor = TileKey {
                lod: key.lod,
                ix: key.ix + 1,
                iy: key.iy,
            };
            if let Some(nb) = self.cache.get(&north_neighbor) {
                for c in 0..TILE_GRID_N {
                    let v_a = tile.vertices[(TILE_GRID_N - 1) * TILE_GRID_N + c];
                    let v_b = nb.vertices[c];
                    let err = (v_a.elev_m as f64 - v_b.elev_m as f64).abs();
                    if err > max_err {
                        max_err = err;
                    }
                }
            }
        }
        self.telemetry.max_seam_mismatch_m = max_err;
        max_err
    }

    fn desired_keys(&self, pos_ned: DVec3) -> Vec<TileKey> {
        // Inner high-detail ring (LOD 3: 2 km tiles), mid ring (LOD 2: 4 km), outer ring (LOD 1: 8 km)
        let mut keys = Vec::new();
        for &(lod, radius_tiles) in &[(3u8, 2i32), (2u8, 2i32), (1u8, 2i32)] {
            let s = BASE_LOD0_SIZE_M / (1 << lod) as f64;
            let cx = (pos_ned.x / s).floor() as i32;
            let cy = (pos_ned.y / s).floor() as i32;
            for dx in -radius_tiles..=radius_tiles {
                for dy in -radius_tiles..=radius_tiles {
                    if lod < 3 && dx.abs() <= 0 && dy.abs() <= 0 {
                        continue;
                    }
                    keys.push(TileKey {
                        lod,
                        ix: cx + dx,
                        iy: cy + dy,
                    });
                }
            }
        }
        keys
    }

    fn find_cached_parent(&self, mut key: TileKey) -> Option<TileKey> {
        while key.lod > 0 {
            key = TileKey {
                lod: key.lod - 1,
                ix: key.ix.div_euclid(2),
                iy: key.iy.div_euclid(2),
            };
            if self.cache.contains_key(&key) {
                return Some(key);
            }
        }
        None
    }

    fn touch_lru(&mut self, key: TileKey) {
        if let Some(pos) = self.lru.iter().position(|k| *k == key) {
            self.lru.remove(pos);
        }
        self.lru.push_back(key);
    }

    fn insert_tile(&mut self, tile: TerrainTile) {
        let key = tile.key;
        self.total_bytes += tile.byte_size;
        self.cache.insert(key, tile);
        self.lru.push_back(key);
        while self.cache.len() > self.budget.max_cached_tiles || self.total_bytes > self.budget.max_cache_bytes {
            if let Some(evict_key) = self.lru.pop_front() {
                if let Some(old) = self.cache.remove(&evict_key) {
                    self.total_bytes = self.total_bytes.saturating_sub(old.byte_size);
                    self.telemetry.evictions += 1;
                }
            } else {
                break;
            }
        }
    }
}

fn build_tile(world: &SceneryWorld, key: TileKey) -> TerrainTile {
    let t0 = Instant::now();
    let (n0, e0, n1, e1) = key.bounds_ned();
    let step_n = (n1 - n0) / (TILE_GRID_N - 1) as f64;
    let step_e = (e1 - e0) / (TILE_GRID_N - 1) as f64;

    let mut vertices = Vec::with_capacity(TILE_GRID_N * TILE_GRID_N);
    for r in 0..TILE_GRID_N {
        let n = n0 + r as f64 * step_n;
        for c in 0..TILE_GRID_N {
            let e = e0 + c as f64 * step_e;
            let (elev, biome, _, _) = world.sample_elevation_and_biome(n, e);
            let h_n = world.elevation_at(n + 12.0, e);
            let h_s = world.elevation_at(n - 12.0, e);
            let h_e = world.elevation_at(n, e + 12.0);
            let h_w = world.elevation_at(n, e - 12.0);
            let dz_dn = (h_n - h_s) / 24.0;
            let dz_de = (h_e - h_w) / 24.0;
            // Render Y-up: (+X = East, +Y = Up, +Z = South = -North)
            let nx = (-dz_de) as f32;
            let ny = 1.0_f32;
            let nz = dz_dn as f32;
            let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-5);
            vertices.push(TileMeshVertex {
                north_m: n as f32,
                elev_m: elev as f32,
                east_m: e as f32,
                normal_yup: [nx / len, ny / len, nz / len],
                color: biome.base_rgb(),
            });
        }
    }

    let mut indices = Vec::with_capacity((TILE_GRID_N - 1) * (TILE_GRID_N - 1) * 6);
    for r in 0..(TILE_GRID_N - 1) {
        for c in 0..(TILE_GRID_N - 1) {
            let i00 = (r * TILE_GRID_N + c) as u32;
            let i10 = ((r + 1) * TILE_GRID_N + c) as u32;
            let i01 = (r * TILE_GRID_N + c + 1) as u32;
            let i11 = ((r + 1) * TILE_GRID_N + c + 1) as u32;
            indices.extend_from_slice(&[i00, i01, i11, i00, i11, i10]);
        }
    }

    let byte_size =
        vertices.len() * std::mem::size_of::<TileMeshVertex>() + indices.len() * std::mem::size_of::<u32>();
    TerrainTile {
        key,
        vertices,
        indices,
        byte_size,
        build_time_ms: t0.elapsed().as_secs_f64() * 1000.0,
    }
}

fn sample_tile_bilinear(tile: &TerrainTile, north_m: f64, east_m: f64) -> f64 {
    let (n0, e0, n1, e1) = tile.key.bounds_ned();
    let u = ((north_m - n0) / (n1 - n0)).clamp(0.0, 1.0) * (TILE_GRID_N - 1) as f64;
    let v = ((east_m - e0) / (e1 - e0)).clamp(0.0, 1.0) * (TILE_GRID_N - 1) as f64;
    let r0 = (u.floor() as usize).min(TILE_GRID_N - 2);
    let c0 = (v.floor() as usize).min(TILE_GRID_N - 2);
    let fu = u - r0 as f64;
    let fv = v - c0 as f64;
    let h00 = tile.vertices[r0 * TILE_GRID_N + c0].elev_m as f64;
    let h01 = tile.vertices[r0 * TILE_GRID_N + c0 + 1].elev_m as f64;
    let h10 = tile.vertices[(r0 + 1) * TILE_GRID_N + c0].elev_m as f64;
    let h11 = tile.vertices[(r0 + 1) * TILE_GRID_N + c0 + 1].elev_m as f64;
    let h0 = h00 + fv * (h01 - h00);
    let h1 = h10 + fv * (h11 - h10);
    h0 + fu * (h1 - h0)
}
