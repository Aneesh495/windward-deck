//! Full G01-G06 acceptance bundle emitter writing verified trajectories, replays,
//! hardware GPU & CPU software PNG frames, offline maps, audio WAVs, and SHA256SUMS.

use crate::gates::{run_all_gates, AcceptanceReport};
use crate::provenance::sha256_hex;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use wd_aircraft::{get_aircraft_by_id, CockpitPanelSpec, GltfAsset, ShippedAircraftId};
use wd_audio::{write_pcm_wav, ProceduralAudioEngine, SAMPLE_RATE_HZ};
use wd_cockpit::{AccessibilitySettings, CameraMode, CockpitCamera, CockpitInstruments};
use wd_controls::{ControllerStatus, FlightReplay, HeadLookState};
use wd_missions::{
    run_demonstration_fixed_wing_crosswind, run_demonstration_helicopter_hover, MissionOutcome,
};
use wd_render_gpu::{build_scene_buffers_with_wind, GpuRenderError, GpuRenderer};
use wd_render_soft::SoftwareRenderer;
use wd_scenery::{
    get_airport_by_icao, render_offline_map_rgba, OfflineMapStyle, SceneryWorld, StreamingBudget,
    TerrainStreamer, TimeOfDayPreset, WeatherCondition, WeatherPreset,
};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile, FIXED_SIM_DT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AcceptanceBundleResult {
    pub output_dir: PathBuf,
    pub report: AcceptanceReport,
    pub artifact_files: Vec<String>,
    pub sha256_manifest_path: PathBuf,
}

pub fn generate_acceptance_bundle(out_dir: &Path) -> Result<AcceptanceBundleResult, String> {
    std::fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let report = run_all_gates()?;

    // Re-capture full replays + visual/audio artifacts for Required Demonstrations 1 & 2
    let (demo1_out, demo1_rep) =
        run_demonstration_fixed_wing_crosswind().map_err(|e| e.to_string())?;
    let (demo2_out, demo2_rep) =
        run_demonstration_helicopter_hover().map_err(|e| e.to_string())?;

    let mut files = Vec::new();

    // 1. Report JSON
    let report_path = out_dir.join("acceptance_report.json");
    let report_json = serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?;
    std::fs::write(&report_path, report_json).map_err(|e| e.to_string())?;
    files.push("acceptance_report.json".to_string());

    // 2. Demo 1 Replays, Trajectory CSV, Maps, Audio WAV, CPU Soft PNG, and Hardware GPU PNG
    emit_demo_artifacts(
        out_dir,
        "demo1",
        ShippedAircraftId::Wd172Skycrest,
        "KPAE",
        WeatherPreset::CrosswindGusts,
        TimeOfDayPreset::Morning,
        &demo1_out,
        &demo1_rep,
        &mut files,
    )?;

    // 3. Demo 2 Replays, Trajectory CSV, Maps, Audio WAV, CPU Soft PNG, and Hardware GPU PNG
    emit_demo_artifacts(
        out_dir,
        "demo2",
        ShippedAircraftId::Wd412Alpine,
        "CO88",
        WeatherPreset::AlpineTurbulence,
        TimeOfDayPreset::GoldenHour,
        &demo2_out,
        &demo2_rep,
        &mut files,
    )?;

    // 4. Emit human-readable Markdown summary & mission CSV alongside JSON report
    let summary_files = crate::report_md::write_markdown_and_csv_summaries(out_dir, &report)?;
    files.extend(summary_files);

    // 4b. Emit & seal cross-crate engineering, polar SVG, dispatch, and dispersion artifacts
    let (eng_files, _eng_report) = crate::flight_engineering_gate::generate_engineering_artifacts(out_dir)?;
    files.extend(eng_files);

    // 5. Write deterministic SHA256SUMS.txt covering every emitted file
    let manifest_path = write_sha256_manifest(out_dir, &files)?;

    Ok(AcceptanceBundleResult {
        output_dir: out_dir.to_path_buf(),
        report,
        artifact_files: files,
        sha256_manifest_path: manifest_path,
    })
}

#[allow(clippy::too_many_arguments)]
fn emit_demo_artifacts(
    out_dir: &Path,
    prefix: &str,
    aircraft_id: ShippedAircraftId,
    airport_icao: &str,
    weather_preset: WeatherPreset,
    tod: TimeOfDayPreset,
    outcome: &MissionOutcome,
    replay: &FlightReplay,
    files: &mut Vec<String>,
) -> Result<(), String> {
    let rep_name = format!("{}.replay.json", prefix);
    replay
        .save_private_local(&out_dir.join(&rep_name))
        .map_err(|e| e.to_string())?;
    files.push(rep_name);

    let csv_name = format!("{}_trajectory.csv", prefix);
    let mut csv = String::from("sample_idx,north_m,east_m,down_m\n");
    for (idx, p) in outcome.route_samples_ned.iter().enumerate() {
        csv.push_str(&format!("{},{:.4},{:.4},{:.4}\n", idx, p[0], p[1], p[2]));
    }
    std::fs::write(out_dir.join(&csv_name), csv).map_err(|e| e.to_string())?;
    files.push(csv_name);

    // Midpoint/climb state setup for deterministic Soft PNG, GPU PNG, Map PNG, Audio WAV
    let spec = get_aircraft_by_id(aircraft_id.as_str()).map_err(|e| e.to_string())?;
    let gltf = GltfAsset::generate_for_aircraft(&spec).map_err(|e| e.to_string())?;
    let panel = CockpitPanelSpec::for_aircraft(&spec);
    let ap = get_airport_by_icao(airport_icao).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap.clone());
    let wx = WeatherCondition::from_presets(weather_preset, tod, ap.primary_runway().end_a.heading_true_deg);
    let lighting = wx.compute_lighting();

    let mut sim = FlightSimulator::new(spec.clone(), SimProfile::Assisted, wx.atmosphere, wx.wind.clone(), 42)
        .map_err(|e| e.to_string())?;
    if aircraft_id == ShippedAircraftId::Wd412Alpine {
        sim.place_in_flight(0.0, 0.0, ap.elevation_m + 35.0, ap.primary_runway().end_a.heading_true_deg, 1.0, 2.0, 12.0, true);
    } else {
        sim.place_in_flight(-220.0, 40.0, ap.elevation_m + 140.0, ap.primary_runway().end_a.heading_true_deg, 4.0, -5.0, 42.0, true);
    }
    let inp = ControlInputs {
        throttle: 0.78,
        collective: 0.62,
        ..Default::default()
    };
    let _ = sim.step_fixed(&inp, &world);

    let mut streamer = TerrainStreamer::new(StreamingBudget::default());
    streamer.preload_around(&world, sim.state.pos_ned_m);

    let mut cam = CockpitCamera::default();
    cam.mode = CameraMode::ExternalChase;
    let pose = cam.compute_pose(
        &spec,
        sim.state.pos_ned_m,
        sim.state.attitude,
        &HeadLookState::default(),
        &streamer.rebase,
        1.0 / 60.0,
    );
    let inst = CockpitInstruments::update_from_sim(
        None,
        &spec,
        &sim.state,
        &sim.last_telemetry,
        &inp,
        ap.datum.approx_mag_variation_deg(),
        29.92,
        Some(ap.primary_runway().evaluate_papi(sim.state.pos_ned_m)),
        ControllerStatus::Connected,
        FIXED_SIM_DT,
    );

    // CPU Software PNG
    let soft_name = format!("{}_soft.png", prefix);
    let mut soft = SoftwareRenderer::new(640, 360);
    let soft_out = soft.render_scene(
        &world,
        &streamer.active_tiles(),
        &gltf,
        &sim.state,
        cam.mode,
        pose,
        &streamer.rebase,
        &lighting,
        &inst,
        &AccessibilitySettings::default(),
    );
    soft_out
        .write_png(&out_dir.join(&soft_name))
        .map_err(|e| e.to_string())?;
    files.push(soft_name);

    // Hardware GPU PNG (Metal on macOS / Vulkan when available)
    match GpuRenderer::new_offscreen(640, 360) {
        Ok(gpu) => {
            let scene = build_scene_buffers_with_wind(
                &world,
                &streamer.active_tiles(),
                &gltf,
                &panel,
                &sim.state,
                &inp,
                cam.mode,
                &streamer.rebase,
                &lighting,
                inst.papi,
                wx.wind.surface_from_deg,
                wx.wind.surface_speed_mps,
            );
            let focus = streamer.rebase.to_render_yup(sim.state.pos_ned_m);
            let gpu_out = gpu
                .render_offscreen_frame(&scene, pose, focus, &lighting)
                .map_err(|e| e.to_string())?;
            let gpu_name = format!("{}_gpu.png", prefix);
            gpu_out
                .write_png(&out_dir.join(&gpu_name))
                .map_err(|e| e.to_string())?;
            files.push(gpu_name);
        }
        Err(GpuRenderError::NoAdapter) => {}
        Err(e) => return Err(e.to_string()),
    }

    // Offline Map PNG
    let map_name = format!("{}_map.png", prefix);
    let track: Vec<_> = outcome
        .route_samples_ned
        .iter()
        .map(|p| wd_math::DVec3::new(p[0], p[1], p[2]))
        .collect();
    let (_meta, map_rgba) = render_offline_map_rgba(
        &world,
        sim.state.pos_ned_m,
        sim.state.pos_ned_m,
        sim.last_telemetry.heading_true_deg,
        &track,
        5500.0,
        256,
        256,
        OfflineMapStyle::SectionalHypsometric,
    );
    write_rgba_png(&out_dir.join(&map_name), 256, 256, &map_rgba)?;
    files.push(map_name);

    // Audio WAV
    let wav_name = format!("{}_audio.wav", prefix);
    let mut audio = ProceduralAudioEngine::new();
    let (pcm, _mix) = audio.synthesize_frame(&spec, &sim.last_telemetry, 22_050 / 2);
    write_pcm_wav(&out_dir.join(&wav_name), &pcm, SAMPLE_RATE_HZ).map_err(|e| e.to_string())?;
    files.push(wav_name);

    Ok(())
}

pub fn write_sha256_manifest(out_dir: &Path, filenames: &[String]) -> Result<PathBuf, String> {
    let mut sorted = filenames.to_vec();
    sorted.sort();
    sorted.dedup();
    let mut lines = Vec::new();
    for name in sorted {
        let p = out_dir.join(&name);
        let bytes = std::fs::read(&p).map_err(|e| format!("reading {} for hash: {}", name, e))?;
        lines.push(format!("{}  {}", sha256_hex(&bytes), name));
    }
    let manifest_path = out_dir.join("SHA256SUMS.txt");
    std::fs::write(&manifest_path, format!("{}\n", lines.join("\n"))).map_err(|e| e.to_string())?;
    Ok(manifest_path)
}

pub fn read_sha256_manifest(manifest_path: &Path) -> Result<BTreeMap<String, String>, String> {
    let text = std::fs::read_to_string(manifest_path).map_err(|e| e.to_string())?;
    let mut map = BTreeMap::new();
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.len() != 2 || parts[0].len() != 64 {
            return Err(format!("malformed SHA256SUMS line: '{}'", trimmed));
        }
        map.insert(parts[1].to_string(), parts[0].to_string());
    }
    Ok(map)
}

fn write_rgba_png(path: &Path, w: u32, h: u32, rgba: &[u8]) -> Result<(), String> {
    let f = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let bw = std::io::BufWriter::new(f);
    let mut enc = png::Encoder::new(bw, w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().map_err(|e| e.to_string())?;
    writer.write_image_data(rgba).map_err(|e| e.to_string())?;
    Ok(())
}
