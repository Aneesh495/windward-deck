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

    let mut dsp = wd_audio::AmbientCockpitDsp::new();
    let quiet = dsp.synthesize_ambient_pcm(
        &wd_audio::AmbientCockpitParams {
            airspeed_kt: 55.0,
            rain_intensity: 0.0,
            flaps_in_transit: false,
            gear_in_transit: false,
            on_ground: false,
            on_turf: false,
            ground_speed_kt: 55.0,
            rotorcraft: false,
        },
        4096,
    );
    let noisy = dsp.synthesize_ambient_pcm(
        &wd_audio::AmbientCockpitParams {
            airspeed_kt: 185.0,
            rain_intensity: 0.9,
            flaps_in_transit: true,
            gear_in_transit: true,
            on_ground: true,
            on_turf: true,
            ground_speed_kt: 50.0,
            rotorcraft: false,
        },
        4096,
    );
    let rms_q: f32 = (quiet.iter().map(|&s| (s as f32).powi(2)).sum::<f32>() / quiet.len() as f32).sqrt();
    let rms_n: f32 = (noisy.iter().map(|&s| (s as f32).powi(2)).sum::<f32>() / noisy.len() as f32).sqrt();
    assert!(rms_n > rms_q * 1.4, "stormy turf+gear ambient RMS ({rms_n}) should exceed calm flight ({rms_q})");
}
