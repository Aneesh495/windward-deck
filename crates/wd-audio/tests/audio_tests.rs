use wd_aircraft::get_aircraft_by_id;
use wd_audio::{write_pcm_wav, ProceduralAudioEngine, SAMPLE_RATE_HZ};
use wd_math::{AtmosphereState, WindField};
use wd_sim::{ControlInputs, FlatTerrain, FlightSimulator, SimProfile};

#[test]
fn procedural_audio_engine_synthesizes_wav_and_touchdown_chirp() {
    let spec = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        1,
    )
    .unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    sim.place_in_flight(0.0, 0.0, 200.0, 0.0, 0.0, 0.0, 42.0, true);
    let _ = sim.step_fixed(&ControlInputs::default(), &terrain).unwrap();

    let mut eng = ProceduralAudioEngine::new();
    let (_air_pcm, air_mix) = eng.synthesize_frame(&spec, &sim.last_telemetry, 1024);
    assert!(!air_mix.tire_chirp_active);

    // Simulate touchdown frame
    let mut td_tel = sim.last_telemetry.clone();
    td_tel.on_ground = true;
    td_tel.ground_speed_kt = 48.0;
    let (td_pcm, td_mix) = eng.synthesize_frame(&spec, &td_tel, 2048);
    assert!(td_mix.tire_chirp_active);
    assert!(td_mix.rms_level > 0.02);

    let wav_path = std::env::temp_dir().join("wd_audio_test.wav");
    write_pcm_wav(&wav_path, &td_pcm, SAMPLE_RATE_HZ).unwrap();
    assert!(std::fs::metadata(&wav_path).unwrap().len() == 44 + (td_pcm.len() as u64) * 2);
    let _ = std::fs::remove_file(&wav_path);

    let minimums = wd_audio::synthesize_callout_pcm(wd_audio::CockpitCalloutKind::DecisionHeightMinimums, 400);
    assert!(minimums.len() > 4000);
    let morse = wd_audio::synthesize_morse_ident_pcm(".. .- ... .");
    assert!(morse.len() > 4000);
}
