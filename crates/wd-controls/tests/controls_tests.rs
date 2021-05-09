use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_controls::*;
use wd_math::{AtmosphereState, WindField};
use wd_sim::{ControlInputs, FlatTerrain, FlightSimulator, SimProfile};

#[test]
fn calibration_wizard_and_invalid_disconnect_safe_hold() {
    let mut profile = ControlBindingProfile::default_hotas();
    let mut wizard = CalibrationWizard::new();
    for raw in [-0.96, -0.4, 0.0, 0.45, 0.98] {
        wizard.push_sweep_sample(ControlAxis::Roll, true, raw).unwrap();
    }
    for c in [0.01, -0.01, 0.005] {
        wizard.push_center_sample(ControlAxis::Roll, true, c).unwrap();
    }
    let report = wizard.finalize(&mut profile).unwrap();
    assert!(report.passed);
    assert!(profile.validate().is_ok());

    // Invalid NaN/stuck axis rejection
    let mut bad_wizard = CalibrationWizard::new();
    bad_wizard.push_sweep_sample(ControlAxis::Pitch, true, 0.1).unwrap();
    bad_wizard.push_sweep_sample(ControlAxis::Pitch, true, 0.12).unwrap();
    bad_wizard.push_sweep_sample(ControlAxis::Pitch, true, 0.11).unwrap();
    assert!(bad_wizard.finalize(&mut profile).is_err());

    // Controller disconnect holds neutral stick and preserves throttle
    let mut mon = ControllerHealthMonitor::default();
    mon.mark_connected("T.16000M HOTAS");
    let mut inputs = ControlInputs::default();
    inputs.aileron = 0.65;
    inputs.elevator = -0.42;
    inputs.throttle = 0.78;
    assert_eq!(mon.apply_or_safe_hold(true, true, &mut inputs), ControllerStatus::Connected);
    assert_eq!(
        mon.apply_or_safe_hold(false, false, &mut inputs),
        ControllerStatus::DisconnectedSafeHold
    );
    assert_eq!(inputs.aileron, 0.0);
    assert_eq!(inputs.elevator, 0.0);
    assert!((inputs.throttle - 0.78).abs() < 1e-9);
}

#[test]
fn deterministic_replay_bit_identical_across_300_ticks() {
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).unwrap();
    let terrain = FlatTerrain { elevation_m: 10.0 };
    let mut sim = FlightSimulator::new(
        spec,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        42,
    )
    .unwrap();
    sim.place_in_flight(0.0, 0.0, 800.0, 90.0, 1.0, 0.0, 48.0, false);

    let mut rec = FlightRecorder::start("KPAE", &sim);
    let mut inputs = ControlInputs::default();
    inputs.throttle = 0.72;
    for t in 0..300 {
        inputs.aileron = if t > 100 { 0.18 } else { 0.0 };
        inputs.elevator = 0.05;
        sim.step_fixed(&inputs, &terrain).unwrap();
        rec.record_tick(&inputs, &sim);
    }
    let replay = rec.finish(&sim);
    let report = replay.verify_and_replay(&terrain).unwrap();
    assert!(report.deterministic_match);
    assert_eq!(report.total_ticks, 300);
}

#[test]
fn opentrack_udp_packet_updates_headlook() {
    let mut hl = HeadLookState::default();
    let mut pkt = Vec::with_capacity(48);
    for val in [10.0_f64, -5.0, 12.0, 25.0, -10.0, 3.0] {
        pkt.extend_from_slice(&val.to_le_bytes());
    }
    assert!(hl.ingest_opentrack_udp(&pkt));
    assert!(hl.head_tracker_connected);
    assert!((hl.yaw_rad - 25.0_f64.to_radians()).abs() < 1e-6);
}
