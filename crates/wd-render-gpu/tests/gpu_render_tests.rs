use wd_aircraft::{get_aircraft_by_id, CockpitPanelSpec, GltfAsset, ShippedAircraftId};
use wd_cockpit::{CameraMode, CockpitCamera};
use wd_controls::HeadLookState;
use wd_math::{AtmosphereState, WindField};
use wd_render_gpu::{build_scene_buffers, GpuRenderError, GpuRenderer};
use wd_scenery::{
    get_airport_by_icao, PapiIndication, SceneryWorld, StreamingBudget, TerrainStreamer,
    TimeOfDayPreset, WeatherCondition, WeatherPreset,
};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile};

#[test]
fn hardware_gpu_offscreen_renders_shadowed_3d_scene_and_png() {
    let gpu = match GpuRenderer::new_offscreen(640, 360) {
        Ok(r) => r,
        Err(GpuRenderError::NoAdapter) => {
            eprintln!("Skipping hardware GPU frame test: no GPU/Vulkan adapter in headless runner");
            return;
        }
        Err(e) => panic!("GPU initialization failed unexpectedly: {:?}", e),
    };

    let ap = get_airport_by_icao("KASE").unwrap();
    let world = SceneryWorld::for_airport(ap);
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd412Alpine.as_str()).unwrap();
    let asset = GltfAsset::generate_for_aircraft(&spec).unwrap();
    let panel = CockpitPanelSpec::for_aircraft(&spec);
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        1,
    )
    .unwrap();
    sim.place_in_flight(0.0, 0.0, 2600.0, 156.0, -2.0, 10.0, 40.0, true);
    let _ = sim.step_fixed(&ControlInputs::default(), &world).unwrap();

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
    let weather = WeatherCondition::from_presets(WeatherPreset::ScatteredClouds, TimeOfDayPreset::GoldenHour, 156.0);
    let lighting = weather.compute_lighting();

    let scene = build_scene_buffers(
        &world,
        &streamer.active_tiles(),
        &asset,
        &panel,
        &sim.state,
        &ControlInputs::default(),
        cam.mode,
        &streamer.rebase,
        &lighting,
        Some(PapiIndication::OnGlideTwoWhiteTwoRed),
    );
    let focus_yup = streamer.rebase.to_render_yup(sim.state.pos_ned_m);
    let frame = gpu
        .render_offscreen_frame(&scene, pose, focus_yup, &lighting)
        .expect("GPU frame render must succeed");

    eprintln!(
        "GPU Adapter: {} ({} / {}), render_ms={:.2}, verts={}, sha={}",
        frame.adapter.name,
        frame.adapter.backend,
        frame.adapter.device_type,
        frame.render_time_ms,
        frame.vertex_count,
        &frame.frame_sha256[..16]
    );
    assert!(frame.vertex_count > 1000);
    assert_eq!(frame.rgba.len(), 640 * 360 * 4);
    // Verify image is non-blank (varying pixels across sky/terrain/aircraft)
    let first_px = &frame.rgba[0..4];
    assert!(frame.rgba.chunks_exact(4).any(|px| px != first_px));

    let png_path = std::env::temp_dir().join("wd_gpu_test.png");
    frame.write_png(&png_path).unwrap();
    assert!(std::fs::metadata(&png_path).unwrap().len() > 2000);
    let _ = std::fs::remove_file(&png_path);

    // Also render Cockpit mode with animated 3D yoke, levers, and illuminated gauge bezels
    cam.mode = CameraMode::Cockpit;
    let cockpit_pose = cam.compute_pose(
        &spec,
        sim.state.pos_ned_m,
        sim.state.attitude,
        &HeadLookState::default(),
        &streamer.rebase,
        1.0 / 60.0,
    );
    let deflected_inputs = ControlInputs {
        aileron: 0.45,
        elevator: -0.25,
        collective: 0.65,
        throttle: 0.72,
        ..Default::default()
    };
    let cockpit_scene = build_scene_buffers(
        &world,
        &streamer.active_tiles(),
        &asset,
        &panel,
        &sim.state,
        &deflected_inputs,
        CameraMode::Cockpit,
        &streamer.rebase,
        &lighting,
        Some(PapiIndication::OnGlideTwoWhiteTwoRed),
    );
    assert!(cockpit_scene.world_vertices.len() > 1000);
    let cockpit_frame = gpu
        .render_offscreen_frame(&cockpit_scene, cockpit_pose, focus_yup, &lighting)
        .expect("Cockpit GPU frame must succeed");
    assert_eq!(cockpit_frame.rgba.len(), 640 * 360 * 4);
}
