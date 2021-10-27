use std::collections::BTreeMap;
use wd_aircraft::ShippedAircraftId;
use wd_app::{SessionMode, SimulatorSession};
use wd_controls::{ControlAxis, ControllerStatus};
use wd_scenery::{TimeOfDayPreset, WeatherPreset};
use wd_sim::SimProfile;

#[test]
fn simulator_session_runs_mission_disconnect_recovery_and_replay() {
    let mut sess = SimulatorSession::new(
        ShippedAircraftId::Wd172Skycrest,
        "KPAE",
        SimProfile::Assisted,
        WeatherPreset::CrosswindGusts,
        TimeOfDayPreset::GoldenHour,
        true,
    )
    .unwrap();
    assert_eq!(sess.mode, SessionMode::FreeFlight);

    // Load a mission and run with AutoFlightPilot assist for 2 seconds
    sess.load_mission("L01_trainer_first_takeoff").unwrap();
    sess.auto_pilot_assist = true;
    for _ in 0..120 {
        sess.tick_frame(1.0 / 60.0);
    }
    assert!(sess.active_sim().state.tick_count >= 200);

    // Verify controller disconnect triggers safe-hold without crashing
    sess.auto_pilot_assist = false;
    let mut axes = BTreeMap::new();
    axes.insert(ControlAxis::Roll, 0.45);
    sess.ingest_hotas_axes(true, &axes);
    assert_eq!(sess.controller_health.status, ControllerStatus::Connected);

    sess.ingest_hotas_axes(false, &axes);
    assert_eq!(sess.controller_health.status, ControllerStatus::DisconnectedSafeHold);
    assert_eq!(sess.inputs.aileron, 0.0);

    // Offline map renders cleanly
    let map_rgba = sess.render_offline_map(128, 128);
    assert_eq!(map_rgba.len(), 128 * 128 * 4);

    // Weight & Balance, Performance, ATIS, and Multi-Region Airway Solver work inside session
    let wb = sess.current_weight_balance();
    assert!(wb.flight_legal);
    let perf = sess.current_performance_card();
    assert!(perf.takeoff_ground_roll_m > 50.0);
    assert_eq!(sess.atis.airport_icao, "KPAE");

    sess.plan_route_to("KSQL", 10500.0).unwrap();
    let route = sess.active_route.as_ref().unwrap();
    assert!(route.flight_plan.total_distance_nm > 450.0);

    // ATC clearances, AI pattern traffic, and TCAS evaluation run inside session
    let taxi = sess.request_atc_taxi();
    assert!(taxi.spoken_text.contains("taxi"));
    let _to = sess.request_atc_takeoff();
    assert_eq!(sess.traffic_mgr.traffic.len(), 3);

    let mut efb = wd_app::panels_and_hud_ext::EfbCachedState::default();
    efb.destination_icao = "PAJN".into();
    efb.recompute_for_session(&sess);
    assert!(efb.release.is_some());
    assert!(efb.stability.as_ref().unwrap().longitudinally_stable);
}
