use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_audio::*;
use wd_math::{AtmosphereState, WindField};
use wd_sim::{ControlInputs, FlatTerrain, FlightSimulator, SimProfile};

#[test]
fn procedural_audio_synthesizes_for_all_aircraft_and_writes_wav() {
    let mut engine = ProceduralAudioEngine::new();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    for id in ShippedAircraftId::ALL {
        let spec = get_aircraft_by_id(id.as_str()).unwrap();
        let mut sim = FlightSimulator::new(
            spec.clone(),
            SimProfile::Assisted,
            AtmosphereState::default(),
            WindField::default(),
            1,
        )
        .unwrap();
        sim.place_in_flight(0.0, 0.0, 500.0, 0.0, 0.0, 0.0, 45.0, false);
        let tel = sim.step_fixed(&ControlInputs::default(), &terrain).unwrap().clone();
        let (pcm, mix) = engine.synthesize_frame(&spec, &tel, 2048);
        assert_eq!(pcm.len(), 2048);
        assert!(mix.rms_level > 0.0);
    }

    let wav_path = std::env::temp_dir().join("wd_audio_test.wav");
    write_pcm_wav(&wav_path, &[0, 1000, -1000, 0], SAMPLE_RATE_HZ).unwrap();
    let meta = std::fs::metadata(&wav_path).unwrap();
    assert_eq!(meta.len(), 44 + 8);
    let _ = std::fs::remove_file(&wav_path);
}
