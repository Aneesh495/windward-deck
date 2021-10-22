use wd_aircraft::get_aircraft_by_id;
use wd_diagnostics::stabilized_approach::ApproachGateSample;
use wd_diagnostics::*;
use wd_math::{AtmosphereState, DVec3, WindField};
use wd_scenery::get_airport_by_icao;
use wd_sim::{
    AircraftSystemsState, ControlInputs, CrashReason, FailureState, FlatTerrain, FlightSimulator,
    SimProfile, FIXED_SIM_DT,
};

#[test]
fn fault_tree_correlates_electrical_icing_and_rotor_cascades() {
    let spec = get_aircraft_by_id("wd22_sparrowhawk").unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        7,
    )
    .unwrap();
    sim.place_in_flight(0.0, 0.0, 350.0, 180.0, 0.0, 0.0, 24.0, true);

    let mut samples = Vec::new();
    for i in 0..60 {
        let mut inputs = ControlInputs {
            throttle: 0.85,
            collective: 0.48,
            ..ControlInputs::default()
        };
        let mut fail = FailureState::default();
        if i >= 20 {
            fail.alternator_failed = true;
            fail.pitot_blocked = true;
            fail.rotor_governor_failed = true;
            fail.apply_to_inputs(&mut inputs);
        }
        let tel = sim.step_fixed(&inputs, &terrain).unwrap().clone();
        let mut sys = AircraftSystemsState::default();
        if i >= 20 {
            sys.pitot_ice_norm = 0.82;
            let mut rb = sim.state.clone();
            rb.bus_volts = 19.8;
            samples.push((rb, tel, sys, fail));
        } else {
            samples.push((sim.state.clone(), tel, sys, fail));
        }
    }

    let ft = analyze_fault_tree(&spec, &samples);
    assert!(ft.causal_chains.iter().any(|c| c.root_cause_code == "FT_ELEC_DEPLETION"));
    assert!(ft.causal_chains.iter().any(|c| c.root_cause_code == "FT_ICING_DEGRADATION"));
    assert!(ft.causal_chains.iter().any(|c| c.root_cause_code == "FT_ROTOR_ENERGY_LOSS"));
    assert!(ft.health_score_pct < 70.0);
    assert_eq!(ft.summary_sha256.len(), 64);
}

#[test]
fn crosswind_dispersion_campaign_and_stabilized_approach_gates_run_cleanly() {
    let cfg = DispersionCampaignConfig {
        aircraft_id: "wd172_skycrest".into(),
        airport_icao: "KPAE".into(),
        trial_count: 8,
        seed: 2026,
        nominal_crosswind_kt: 9.0,
        gust_spread_kt: 4.0,
        turbulence_intensity: 0.2,
        approach_distance_m: 900.0,
        profile: SimProfile::Assisted,
    };
    let report = run_crosswind_dispersion_campaign(&cfg).unwrap();
    assert_eq!(report.trials.len(), 8);
    assert!(report.successful_touchdowns >= 6, "expected >=6 safe touchdowns, got {}", report.successful_touchdowns);
    assert!(report.p95_abs_lateral_error_m < 35.0);
    assert_eq!(report.campaign_sha256.len(), 64);

    let spec = get_aircraft_by_id("wd172_skycrest").unwrap();
    let ap = get_airport_by_icao("KPAE").unwrap();
    let rwy = ap.primary_runway().clone();
    let hdg_rad = rwy.end_a.heading_true_deg.to_radians();
    let dir_n = hdg_rad.cos();
    let dir_e = hdg_rad.sin();
    let trace = vec![
        ApproachGateSample {
            sim_time_s: 0.0,
            pos_ned_m: DVec3::new(rwy.end_a.threshold_north_m - dir_n * 3500.0, rwy.end_a.threshold_east_m - dir_e * 3500.0, -305.0),
            agl_ft: 1000.0,
            ias_kt: 66.0,
            vsi_fpm: -550.0,
            flaps: 0.5,
            gear_down: true,
            pitch_deg: -1.5,
            roll_deg: 2.0,
        },
        ApproachGateSample {
            sim_time_s: 45.0,
            pos_ned_m: DVec3::new(rwy.end_a.threshold_north_m - dir_n * 1650.0, rwy.end_a.threshold_east_m - dir_e * 1650.0, -152.0),
            agl_ft: 500.0,
            ias_kt: 63.0,
            vsi_fpm: -520.0,
            flaps: 1.0,
            gear_down: true,
            pitch_deg: -1.0,
            roll_deg: 1.5,
        },
        ApproachGateSample {
            sim_time_s: 78.0,
            pos_ned_m: DVec3::new(rwy.end_a.threshold_north_m - dir_n * 500.0, rwy.end_a.threshold_east_m - dir_e * 500.0, -61.0),
            agl_ft: 200.0,
            ias_kt: 61.0,
            vsi_fpm: -480.0,
            flaps: 1.0,
            gear_down: true,
            pitch_deg: 0.5,
            roll_deg: -1.0,
        },
    ];
    let stab = evaluate_stabilized_approach(&spec, &rwy, &trace);
    assert!(stab.all_gates_stabilized);
    assert!(!stab.go_around_advised);
    let svg = render_approach_profile_svg(&rwy, &trace);
    assert!(svg.contains("<polyline"));
}

#[test]
fn structural_fatigue_tracks_over_g_and_hard_touchdowns() {
    let spec = get_aircraft_by_id("wd172_skycrest").unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        3,
    )
    .unwrap();
    sim.place_in_flight(0.0, 0.0, 400.0, 0.0, 0.0, 0.0, 48.0, true);
    let mut tels = Vec::new();
    for _ in 0..100 {
        let mut t = sim.step_fixed(&ControlInputs { throttle: 0.75, ..ControlInputs::default() }, &terrain).unwrap().clone();
        t.load_factor_g = 4.9; // beyond Cessna +3.8G utility limit
        t.crash = CrashReason::None;
        tels.push(t);
    }
    assert!(FIXED_SIM_DT < 0.01);
    let fatigue = accumulate_structural_fatigue(&spec, &tels);
    assert_eq!(fatigue.maintenance_status, FatigueMaintenanceStatus::MandatoryGroundingInspection);
    assert!(fatigue.total_damage_index > 0.5);
}
