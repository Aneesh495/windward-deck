use wd_aircraft::get_aircraft_by_id;
use wd_math::{AtmosphereState, WindField};
use wd_sim::{ControlInputs, FlatTerrain, FlightSimulator, SimProfile};

#[test]
fn failure_modes_degrade_systems_and_preserve_determinism() {
    let skycrest = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut sim = FlightSimulator::new(
        skycrest,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        42,
    )
    .expect("sim init");
    let terrain = FlatTerrain { elevation_m: 0.0 };
    sim.place_in_flight(0.0, 0.0, 800.0, 0.0, 2.0, 0.0, 48.0, false);

    let inputs = ControlInputs {
        throttle: 0.78,
        engine_running_cmd: true,
        ..Default::default()
    };
    for _ in 0..120 {
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    let baseline_ias = sim.last_telemetry.ias_kt;
    let baseline_volts = sim.state.bus_volts;
    assert!(baseline_ias > 75.0);
    assert!(baseline_volts >= 27.0);

    // Inject engine failure, alternator failure, pitot freeze, and fuel leak
    sim.failures.engine_failed = true;
    sim.failures.alternator_failed = true;
    sim.failures.pitot_blocked = true;
    sim.failures.frozen_ias_kt = Some(baseline_ias);
    sim.failures.fuel_leak_kgps = 0.05;
    assert_eq!(sim.failures.active_count(), 4);

    let fuel_before = sim.state.total_fuel_kg();
    let battery_before = sim.state.battery_charge_ah;
    for _ in 0..240 {
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(sim.last_telemetry.engine_power_pct < 25.0);
    assert!(sim.state.battery_charge_ah < battery_before);
    assert!(sim.state.total_fuel_kg() <= fuel_before - 0.09);
    assert!((sim.last_telemetry.ias_kt - baseline_ias).abs() < 1e-6);

    sim.failures.clear_all();
    assert_eq!(sim.failures.active_count(), 0);
}
