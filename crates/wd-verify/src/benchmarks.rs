//! Separate benchmarks for Headless 120 Hz Physics, CPU Software Rendering, Hardware GPU Rendering,
//! and Terrain Streaming/Corridor Worst-Case Footprint & Pacing (G04, G05).

use serde::{Deserialize, Serialize};
use std::time::Instant;
use wd_aircraft::{get_aircraft_by_id, CockpitPanelSpec, GltfAsset};
use wd_cockpit::{AccessibilitySettings, CameraMode, CockpitCamera, CockpitInstruments};
use wd_controls::{ControllerStatus, HeadLookState};
use wd_math::{AtmosphereState, DVec3, WindField};
use wd_render_gpu::{build_scene_buffers_with_wind, GpuRenderError, GpuRenderer};
use wd_render_soft::SoftwareRenderer;
use wd_scenery::{
    get_airport_by_icao, CorridorWorld, HardwareSpecRecommendation, SceneryWorld, StreamingBudget,
    TerrainStreamer, TimeOfDayPreset, WeatherCondition, WeatherPreset,
};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile, TerrainSurfaceQuery, FIXED_SIM_DT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeadlessSimBenchResult {
    pub steps_executed: u64,
    pub wall_ms: f64,
    pub steps_per_sec: f64,
    pub ms_per_step: f64,
    pub realtime_factor: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SoftRenderBenchResult {
    pub width: u32,
    pub height: u32,
    pub frames_rendered: u32,
    pub mean_frame_ms: f64,
    pub worst_frame_ms: f64,
    pub last_triangle_count: u64,
    pub sample_frame_sha256: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GpuRenderBenchResult {
    pub available: bool,
    pub adapter_name: String,
    pub backend: String,
    pub device_type: String,
    pub width: u32,
    pub height: u32,
    pub frames_rendered: u32,
    pub mean_frame_ms: f64,
    pub worst_frame_ms: f64,
    pub vertex_count: usize,
    pub sample_frame_sha256: String,
    pub fallback_reason: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneryStreamingBenchResult {
    pub airport_icao: String,
    pub max_seam_error_m: f64,
    pub unloaded_fallback_queries: u64,
    pub rebase_count: u64,
    pub peak_resident_tiles: usize,
    pub peak_cache_bytes: usize,
    pub worst_stream_update_ms: f64,
    pub corridor_distance_m: f64,
    pub corridor_max_step_jump_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PerformanceSuiteReport {
    pub headless_sim: HeadlessSimBenchResult,
    pub cpu_soft_render: SoftRenderBenchResult,
    pub hardware_gpu_render: GpuRenderBenchResult,
    pub scenery_streaming: SceneryStreamingBenchResult,
    pub hardware_profiles: Vec<HardwareSpecRecommendation>,
}

pub fn run_headless_sim_bench(steps: u64) -> Result<HeadlessSimBenchResult, String> {
    let spec = get_aircraft_by_id("wd172_skycrest").map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao("KASE").map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap);
    let mut sim = FlightSimulator::new(
        spec,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        101,
    )
    .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, 2600.0, 156.0, 1.0, 5.0, 52.0, false);
    let inputs = ControlInputs {
        throttle: 0.72,
        aileron: 0.04,
        ..Default::default()
    };

    let t0 = Instant::now();
    for _ in 0..steps {
        sim.step_fixed(&inputs, &world).map_err(|e| e.to_string())?;
    }
    let wall_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let wall_s = (wall_ms / 1000.0).max(1e-6);
    let sps = steps as f64 / wall_s;
    Ok(HeadlessSimBenchResult {
        steps_executed: steps,
        wall_ms,
        steps_per_sec: sps,
        ms_per_step: wall_ms / steps.max(1) as f64,
        realtime_factor: sps / 120.0,
    })
}

pub fn run_soft_render_bench(frames: u32, width: u32, height: u32) -> Result<SoftRenderBenchResult, String> {
    let spec = get_aircraft_by_id("wd412_alpine").map_err(|e| e.to_string())?;
    let asset = GltfAsset::generate_for_aircraft(&spec).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao("KASE").map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap);
    let wx = WeatherCondition::from_presets(WeatherPreset::ScatteredClouds, TimeOfDayPreset::GoldenHour, 156.0);
    let lighting = wx.compute_lighting();

    let mut sim = FlightSimulator::new(spec.clone(), SimProfile::Assisted, wx.atmosphere, wx.wind.clone(), 7)
        .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, 2650.0, 156.0, -1.5, 8.0, 38.0, true);
    let _ = sim.step_fixed(&ControlInputs::default(), &world);

    let mut streamer = TerrainStreamer::new(StreamingBudget::default());
    streamer.preload_around(&world, sim.state.pos_ned_m);

    let mut cam = CockpitCamera::default();
    cam.mode = CameraMode::ExternalChase;
    let inst = CockpitInstruments::update_from_sim(
        None,
        &spec,
        &sim.state,
        &sim.last_telemetry,
        &ControlInputs::default(),
        8.4,
        29.92,
        None,
        ControllerStatus::KeyboardFallbackOnly,
        FIXED_SIM_DT,
    );
    let a11y = AccessibilitySettings::default();
    let mut soft = SoftwareRenderer::new(width, height);

    let mut sum_ms = 0.0;
    let mut worst_ms = 0.0_f64;
    let mut last_tris = 0u64;
    let mut last_sha = String::new();

    for i in 0..frames.max(1) {
        let _ = sim.step_fixed(&ControlInputs::default(), &world);
        let pose = cam.compute_pose(
            &spec,
            sim.state.pos_ned_m,
            sim.state.attitude,
            &HeadLookState::default(),
            &streamer.rebase,
            1.0 / 30.0,
        );
        let out = soft.render_scene(
            &world,
            &streamer.active_tiles(),
            &asset,
            &sim.state,
            cam.mode,
            pose,
            &streamer.rebase,
            &lighting,
            &inst,
            &a11y,
        );
        sum_ms += out.render_time_ms;
        worst_ms = worst_ms.max(out.render_time_ms);
        last_tris = out.triangle_count;
        if i == 0 {
            last_sha = out.frame_sha256;
        }
    }

    Ok(SoftRenderBenchResult {
        width,
        height,
        frames_rendered: frames.max(1),
        mean_frame_ms: sum_ms / frames.max(1) as f64,
        worst_frame_ms: worst_ms,
        last_triangle_count: last_tris,
        sample_frame_sha256: last_sha,
    })
}

pub fn run_gpu_render_bench(frames: u32, width: u32, height: u32) -> Result<GpuRenderBenchResult, String> {
    let gpu = match GpuRenderer::new_offscreen(width, height) {
        Ok(g) => g,
        Err(GpuRenderError::NoAdapter) => {
            return Ok(GpuRenderBenchResult {
                available: false,
                adapter_name: "None (headless environment)".into(),
                backend: "None".into(),
                device_type: "None".into(),
                width,
                height,
                frames_rendered: 0,
                mean_frame_ms: 0.0,
                worst_frame_ms: 0.0,
                vertex_count: 0,
                sample_frame_sha256: String::new(),
                fallback_reason: Some("No Vulkan/Metal adapter exposed in headless runner".into()),
            });
        }
        Err(e) => return Err(e.to_string()),
    };

    let spec = get_aircraft_by_id("wd412_alpine").map_err(|e| e.to_string())?;
    let asset = GltfAsset::generate_for_aircraft(&spec).map_err(|e| e.to_string())?;
    let panel = CockpitPanelSpec::for_aircraft(&spec);
    let ap = get_airport_by_icao("KASE").map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap);
    let wx = WeatherCondition::from_presets(WeatherPreset::ScatteredClouds, TimeOfDayPreset::GoldenHour, 156.0);
    let lighting = wx.compute_lighting();

    let mut sim = FlightSimulator::new(spec.clone(), SimProfile::Assisted, wx.atmosphere, wx.wind.clone(), 7)
        .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, 2650.0, 156.0, -1.5, 8.0, 38.0, true);
    let _ = sim.step_fixed(&ControlInputs::default(), &world);

    let mut streamer = TerrainStreamer::new(StreamingBudget::default());
    streamer.preload_around(&world, sim.state.pos_ned_m);
    let mut cam = CockpitCamera::default();
    cam.mode = CameraMode::ExternalChase;

    let mut sum_ms = 0.0;
    let mut worst_ms = 0.0_f64;
    let mut verts = 0usize;
    let mut sha = String::new();
    let mut meta_out = None;

    for i in 0..frames.max(1) {
        let _ = sim.step_fixed(&ControlInputs::default(), &world);
        let pose = cam.compute_pose(
            &spec,
            sim.state.pos_ned_m,
            sim.state.attitude,
            &HeadLookState::default(),
            &streamer.rebase,
            1.0 / 60.0,
        );
        let scene = build_scene_buffers_with_wind(
            &world,
            &streamer.active_tiles(),
            &asset,
            &panel,
            &sim.state,
            &ControlInputs::default(),
            cam.mode,
            &streamer.rebase,
            &lighting,
            None,
            wx.wind.surface_from_deg,
            wx.wind.surface_speed_mps,
        );
        let focus = streamer.rebase.to_render_yup(sim.state.pos_ned_m);
        let out = gpu
            .render_offscreen_frame(&scene, pose, focus, &lighting)
            .map_err(|e| e.to_string())?;
        sum_ms += out.render_time_ms;
        worst_ms = worst_ms.max(out.render_time_ms);
        verts = out.vertex_count;
        if i == 0 {
            sha = out.frame_sha256;
            meta_out = Some(out.adapter);
        }
    }
    let meta = meta_out.unwrap();
    Ok(GpuRenderBenchResult {
        available: true,
        adapter_name: meta.name,
        backend: meta.backend,
        device_type: meta.device_type,
        width,
        height,
        frames_rendered: frames.max(1),
        mean_frame_ms: sum_ms / frames.max(1) as f64,
        worst_frame_ms: worst_ms,
        vertex_count: verts,
        sample_frame_sha256: sha,
        fallback_reason: None,
    })
}

pub fn run_scenery_streaming_bench() -> Result<SceneryStreamingBenchResult, String> {
    let kpae = get_airport_by_icao("KPAE").map_err(|e| e.to_string())?;
    let kase = get_airport_by_icao("KASE").map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(kase.clone());
    let mut streamer = TerrainStreamer::new(StreamingBudget {
        max_cached_tiles: 48,
        max_cache_bytes: 16 * 1024 * 1024,
        max_tile_builds_per_update: 64,
        view_radius_m: 16_000,
    });
    streamer.preload_around(&world, DVec3::new(0.0, 0.0, -2800.0));
    let mut max_seam = streamer.audit_seam_continuity();
    let mut worst_ms = 0.0_f64;
    let mut peak_tiles = streamer.telemetry.resident_tiles;
    let mut peak_bytes = streamer.telemetry.cache_bytes;

    // Fly 32 km route forcing multiple tile builds, LRU evictions, and independent origin rebases
    for step in 1..=16 {
        let pos = DVec3::new(step as f64 * 2000.0, step as f64 * 900.0, -3200.0);
        let t0 = Instant::now();
        streamer.update_around(&world, pos);
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        worst_ms = worst_ms.max(dt_ms);
        max_seam = max_seam.max(streamer.audit_seam_continuity());
        peak_tiles = peak_tiles.max(streamer.telemetry.resident_tiles);
        peak_bytes = peak_bytes.max(streamer.telemetry.cache_bytes);
    }
    let far_h = streamer.query_loaded_or_fallback(&world, 120_000.0, -95_000.0);
    if !far_h.is_finite() {
        return Err("unloaded fallback query returned non-finite elevation".into());
    }

    // Long >180 km CorridorWorld seam continuity audit
    let corridor = CorridorWorld::between_airports(kpae, kase);
    let mut max_jump = 0.0_f64;
    for i in 0..80 {
        let f = i as f64 / 79.0;
        let n = corridor.dst_center_ned_m[0] * f;
        let e = corridor.dst_center_ned_m[1] * f;
        let s1 = corridor.sample_ned(n, e);
        let s2 = corridor.sample_ned(n + 5.0, e + 5.0);
        max_jump = max_jump.max((s1.elevation_m - s2.elevation_m).abs());
    }

    Ok(SceneryStreamingBenchResult {
        airport_icao: "KASE".into(),
        max_seam_error_m: max_seam,
        unloaded_fallback_queries: streamer.telemetry.unloaded_fallback_queries,
        rebase_count: streamer.telemetry.rebase_count,
        peak_resident_tiles: peak_tiles,
        peak_cache_bytes: peak_bytes,
        worst_stream_update_ms: worst_ms,
        corridor_distance_m: corridor.corridor_length_m,
        corridor_max_step_jump_m: max_jump,
    })
}

pub fn run_benchmark_suite() -> Result<PerformanceSuiteReport, String> {
    Ok(PerformanceSuiteReport {
        headless_sim: run_headless_sim_bench(2400)?,
        cpu_soft_render: run_soft_render_bench(3, 480, 270)?,
        hardware_gpu_render: run_gpu_render_bench(3, 640, 360)?,
        scenery_streaming: run_scenery_streaming_bench()?,
        hardware_profiles: HardwareSpecRecommendation::published_profiles(),
    })
}
