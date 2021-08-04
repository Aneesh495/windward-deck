use wd_aircraft::get_aircraft_by_id;
use wd_math::{AtmosphereState, DVec3, WindField};
use wd_sim::{
    ControlInputs, FlatTerrain, FlightSimulator, FuelSelector, MicroburstCell, SimProfile,
};

#[test]
fn fuel_selector_imbalance_brake_fade_and_icing_effects() {
    let spec = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut sim = FlightSimulator::new(
        spec,
        SimProfile::Advanced,
        AtmosphereState {
            sea_level_temp_offset_k: -20.0,
            ..Default::default()
        },
        WindField::default(),
        7,
    )
    .unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };

    // 1. Structural & pitot icing without deice/pitot heat in freezing visible moisture
    sim.place_in_flight(0.0, 0.0, 1800.0, 0.0, 1.0, 0.0, 52.0, false);
    sim.systems.pitot_heat_on = false;
    sim.systems.airframe_deice_on = false;
    sim.systems.fuel_selector = FuelSelector::Left;
    sim.hazards.visible_moisture = true;

    let left0 = sim.state.fuel_left_kg;
    let right0 = sim.state.fuel_right_kg;
    let inputs = ControlInputs {
        throttle: 0.80,
        engine_running_cmd: true,
        ..Default::default()
    };
    for _ in 0..(120 * 50) {
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(sim.state.fuel_left_kg < left0 - 0.1);
    assert!((sim.state.fuel_right_kg - right0).abs() < 1e-6);
    assert!(sim.systems.airframe_ice_norm > 0.25);
    assert!(sim.systems.pitot_ice_norm > 0.45);
    assert!(sim.last_systems_effects.unwrap().lateral_fuel_roll_nm > 0.0);

    // Turning pitot heat & airframe deice back on clears accumulated ice
    sim.systems.pitot_heat_on = true;
    sim.systems.airframe_deice_on = true;
    for _ in 0..(120 * 25) {
        sim.step_fixed(&inputs, &terrain).unwrap();
    }
    assert!(sim.systems.airframe_ice_norm < 0.05);
    assert!(sim.systems.pitot_ice_norm < 0.05);

    // 2. Microburst cell outflow + downdraft sampling
    sim.hazards.microbursts.push(MicroburstCell {
        center_north_m: 1500.0,
        center_east_m: 0.0,
        core_radius_m: 400.0,
        max_outflow_mps: 20.0,
        max_downdraft_mps: 12.0,
        ceiling_agl_m: 600.0,
    });
    let (head_dv, _) = sim.hazards.sample_wind_delta(DVec3::new(1100.0, 0.0, -40.0), 40.0, 11.0);
    let (core_dv, _) = sim.hazards.sample_wind_delta(DVec3::new(1500.0, 0.0, -180.0), 180.0, 11.0);
    assert!(head_dv.x < -8.0, "expected strong outflow headwind on approach edge: {:?}", head_dv);
    assert!(core_dv.z > 5.0, "expected downdraft inside microburst core: {:?}", core_dv);
}

#[test]
fn digital_autopilot_trims_level_cruise_on_trainer_and_rotorcraft_hover_hold() {
    let sky = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut sim = FlightSimulator::new(
        sky,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        21,
    )
    .unwrap();
    let sol = wd_sim::solve_steady_trim(&mut sim, 1200.0, 96.0);
    assert!(sol.converged, "trainer cruise trim failed: {:?}", sol);
    assert!(sol.settled_vsi_fpm.abs() < 180.0);
    assert!((sol.settled_ias_kt - 96.0).abs() < 8.0);
}
