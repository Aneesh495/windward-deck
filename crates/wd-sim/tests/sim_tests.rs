use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_math::{AtmosphereState, DVec3, ThermalCell, WindField, KT_TO_MPS};
use wd_sim::*;

#[test]
fn all_six_aircraft_rest_stably_on_ground() {
    let terrain = FlatTerrain { elevation_m: 120.0 };
    for id in ShippedAircraftId::ALL {
        let spec = get_aircraft_by_id(id.as_str()).unwrap();
        let mut sim = FlightSimulator::new(
            spec,
            SimProfile::Assisted,
            AtmosphereState::default(),
            WindField::default(),
            1,
        )
        .unwrap();
        sim.wind.surface_speed_mps = 0.0;
        sim.wind.turbulence_intensity = 0.0;
        sim.place_on_ground(0.0, 0.0, 90.0, &terrain, false);

        let mut inputs = ControlInputs::default();
        inputs.parking_brake = true;
        inputs.engine_running_cmd = false;
        inputs.throttle = 0.0;

        for _ in 0..360 {
            let tel = sim.step_fixed(&inputs, &terrain).unwrap();
            assert!(!tel.crash.is_crashed(), "unexpected crash on ground for {}", id.as_str());
        }
        assert!(sim.state.on_ground, "{} drifted off ground", id.as_str());
        assert!(sim.last_telemetry.altitude_agl_ft < 10.0);
    }
}

#[test]
fn fixed_wing_trainer_takeoff_and_climb() {
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).unwrap();
    let terrain = FlatTerrain { elevation_m: 50.0 };
    let mut sim = FlightSimulator::new(
        spec,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        42,
    )
    .unwrap();
    sim.wind.surface_speed_mps = 0.0;
    sim.wind.turbulence_intensity = 0.0;
    sim.place_on_ground(0.0, 0.0, 0.0, &terrain, true);

    let mut inputs = ControlInputs::default();
    inputs.throttle = 1.0;
    inputs.flaps = 0.25;

    for _ in 0..3600 {
        if sim.last_telemetry.ias_kt > 52.0 {
            let target_pitch = 8.5_f64.to_radians();
            let euler = sim.state.attitude.to_euler();
            inputs.elevator = (2.4 * (target_pitch - euler.pitch) - 0.6 * sim.state.omega_body_rps.y).clamp(-0.85, 0.85);
        }
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(!sim.state.on_ground, "trainer should be airborne");
    assert!(sim.last_telemetry.altitude_agl_ft > 150.0, "trainer should climb > 150 ft AGL");
    assert!(!sim.state.crash.is_crashed());
}

#[test]
fn glider_winch_launch_and_thermal_soaring() {
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd24Albatross.as_str()).unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut wind = WindField::default();
    wind.surface_speed_mps = 0.0;
    wind.aloft_speed_mps = 0.0;
    wind.turbulence_intensity = 0.0;
    wind.thermals.push(ThermalCell {
        center_north_m: 0.0,
        center_east_m: 0.0,
        radius_m: 600.0,
        base_alt_m: 100.0,
        top_alt_m: 2000.0,
        peak_updraft_mps: 4.5,
    });

    let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), wind, 5).unwrap();
    sim.place_in_flight(0.0, 0.0, 600.0, 0.0, 2.5, 0.0, 26.0, false);
    let alt_start = sim.state.altitude_msl_m();

    let mut inputs = ControlInputs::default();
    inputs.gear_down = false;
    for _ in 0..600 {
        let euler = sim.state.attitude.to_euler();
        inputs.elevator = (2.5 * (2.5_f64.to_radians() - euler.pitch) - 0.8 * sim.state.omega_body_rps.y).clamp(-0.4, 0.4);
        inputs.aileron = (-2.0 * euler.roll - 0.5 * sim.state.omega_body_rps.x).clamp(-0.4, 0.4);
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(sim.state.altitude_msl_m() > alt_start + 5.0, "glider should gain altitude in thermal");
}

#[test]
fn rotorcraft_hover_and_autorotation_rpm_retention() {
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd22Sparrowhawk.as_str()).unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut sim = FlightSimulator::new(
        spec,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        19,
    )
    .unwrap();
    sim.wind.surface_speed_mps = 0.0;
    sim.wind.turbulence_intensity = 0.0;
    sim.place_on_ground(0.0, 0.0, 0.0, &terrain, true);

    // Takeoff into hover
    let mut inputs = ControlInputs::default();
    inputs.throttle = 1.0;
    inputs.collective = 0.64;
    for _ in 0..720 {
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(!sim.state.on_ground, "helicopter should lift off");
    assert!(sim.last_telemetry.altitude_agl_ft > 25.0);

    // Cut engine at altitude -> enter autorotation with lowered collective
    sim.place_in_flight(0.0, 0.0, 450.0, 0.0, -4.0, 0.0, 45.0 * KT_TO_MPS, true);
    inputs.engine_running_cmd = false;
    inputs.throttle = 0.0;
    inputs.collective = 0.05;
    for _ in 0..480 {
        let euler = sim.state.attitude.to_euler();
        inputs.elevator = (2.0 * (-5.0_f64.to_radians() - euler.pitch)).clamp(-0.5, 0.5);
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(
        sim.state.rotor_rpm > 350.0,
        "autorotation airflow must keep rotor RPM alive (got {})",
        sim.state.rotor_rpm
    );
}

#[test]
fn time_accel_matches_x1_exact_tick_sequence_and_snapshot_roundtrips() {
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd208Caravaner.as_str()).unwrap();
    let terrain = FlatTerrain { elevation_m: 10.0 };
    let mut sim_x1 = FlightSimulator::new(
        spec.clone(),
        SimProfile::Advanced,
        AtmosphereState::default(),
        WindField::default(),
        99,
    )
    .unwrap();
    let mut sim_x4 = FlightSimulator::new(
        spec,
        SimProfile::Advanced,
        AtmosphereState::default(),
        WindField::default(),
        99,
    )
    .unwrap();
    sim_x1.place_in_flight(0.0, 0.0, 1000.0, 45.0, 1.0, 5.0, 62.0, false);
    sim_x4.place_in_flight(0.0, 0.0, 1000.0, 45.0, 1.0, 5.0, 62.0, false);
    sim_x4.time_accel = TimeAccel::X4;

    let mut inputs = ControlInputs::default();
    inputs.throttle = 0.7;
    for _ in 0..40 {
        sim_x1.step_fixed(&inputs, &terrain).unwrap();
    }
    for _ in 0..10 {
        sim_x4.step_accelerated(&inputs, &terrain).unwrap();
    }
    assert_eq!(sim_x1.state.tick_count, sim_x4.state.tick_count);
    assert!((sim_x1.state.pos_ned_m - sim_x4.state.pos_ned_m).length() < 1e-10);

    // Snapshot & integrity verification
    let mut snap = sim_x1.snapshot();
    let mut sim_restored = FlightSimulator::new(
        get_aircraft_by_id(ShippedAircraftId::Wd208Caravaner.as_str()).unwrap(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        1,
    )
    .unwrap();
    sim_restored.restore_snapshot(&snap).unwrap();
    assert_eq!(sim_restored.state.tick_count, sim_x1.state.tick_count);

    snap.state.pos_ned_m = DVec3::new(9999.0, 0.0, -500.0);
    assert!(sim_restored.restore_snapshot(&snap).is_err());
}

#[test]
fn jsbsim_differential_reference_suite_passes() {
    let report = run_jsbsim_reference_suite();
    for c in &report.cases {
        assert!(
            c.passed,
            "JSBSim case {} failed: expected {} {}, got {} {} (err {} > tol {})",
            c.case_id, c.expected_value, c.unit, c.observed_value, c.unit, c.abs_error, c.tolerance
        );
    }
    assert!(report.all_passed);
}
