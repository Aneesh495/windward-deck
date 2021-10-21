use wd_aircraft::{get_aircraft_by_id, GltfAsset, ShippedAircraftId};
use wd_cockpit::{AccessibilitySettings, CameraMode, CockpitCamera, CockpitInstruments};
use wd_controls::{ControllerStatus, HeadLookState};
use wd_math::{AtmosphereState, WindField};
use wd_render_soft::SoftwareRenderer;
use wd_scenery::{
    get_airport_by_icao, SceneryWorld, StreamingBudget, TerrainStreamer, TimeOfDayPreset,
    WeatherCondition, WeatherPreset,
};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile};

#[test]
fn software_reference_renderer_produces_deterministic_frame_and_png() {
    let ap = get_airport_by_icao("KPAE").unwrap();
    let world = SceneryWorld::for_airport(ap);
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).unwrap();
    let asset = GltfAsset::generate_for_aircraft(&spec).unwrap();
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        1,
    )
    .unwrap();
    sim.place_in_flight(0.0, 0.0, 450.0, 163.0, 2.0, 12.0, 48.0, true);
    let tel = sim.step_fixed(&ControlInputs::default(), &world).unwrap().clone();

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
    let weather = WeatherCondition::from_presets(WeatherPreset::ScatteredClouds, TimeOfDayPreset::GoldenHour, 163.0);
    let lighting = weather.compute_lighting();
    let inst = CockpitInstruments::update_from_sim(
        None,
        &spec,
        &sim.state,
        &tel,
        &ControlInputs::default(),
        15.0,
        29.92,
        None,
        ControllerStatus::Connected,
        1.0 / 60.0,
    );

    let mut renderer = SoftwareRenderer::new(320, 180);
    let f1 = renderer.render_scene(
        &world,
        &streamer.active_tiles(),
        &asset,
        &sim.state,
        cam.mode,
        pose,
        &streamer.rebase,
        &lighting,
        &inst,
        &AccessibilitySettings::default(),
    );
    let f2 = renderer.render_scene(
        &world,
        &streamer.active_tiles(),
        &asset,
        &sim.state,
        cam.mode,
        pose,
        &streamer.rebase,
        &lighting,
        &inst,
        &AccessibilitySettings::default(),
    );
    assert_eq!(f1.frame_sha256, f2.frame_sha256);
    assert!(f1.triangle_count > 100);

    let png_path = std::env::temp_dir().join("wd_soft_test.png");
    f1.write_png(&png_path).unwrap();
    assert!(std::fs::metadata(&png_path).unwrap().len() > 500);
    let _ = std::fs::remove_file(&png_path);

    let rain_wx = WeatherCondition::from_presets(WeatherPreset::RainMist, TimeOfDayPreset::Morning, 163.0);
    let rain_light = rain_wx.compute_lighting();
    let mut buf = f1.rgba.clone();
    let st = wd_render_soft::apply_soft_atmosphere_and_particles(&mut buf, f1.width, f1.height, &rain_light, 4.2, 95.0, 5.0, true);
    assert!(st.cloud_pixels_drawn > 100);
    assert!(st.rain_streaks_drawn > 10);
}
