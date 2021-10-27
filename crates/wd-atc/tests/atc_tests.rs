use wd_atc::*;
use wd_math::DVec3;
use wd_scenery::{get_airport_by_icao, TimeOfDayPreset, WeatherCondition, WeatherPreset};

#[test]
fn atc_clearances_closed_pattern_and_tcas_advisories_work() {
    let ap = get_airport_by_icao("KPAE").unwrap();
    let wx = WeatherCondition::from_presets(
        WeatherPreset::Clear,
        TimeOfDayPreset::Morning,
        ap.primary_runway().end_a.heading_true_deg,
    );
    let mut mgr = TrafficPatternManager::seed_for_airport(ap.clone());
    assert_eq!(mgr.traffic.len(), 3);

    for _ in 0..40 {
        mgr.step(1.0);
    }
    assert!(mgr.traffic.iter().all(|t| t.pos_ned_m.x.is_finite()));

    let mut atc = AtcController::new(ap.clone(), "N172WD", "ALPHA");
    let taxi = atc.request_taxi(&wx);
    assert!(taxi.spoken_text.contains("hold short"));
    let ifr = atc.issue_ifr_clearance("KSQL", 9000.0, 4210);
    assert!(ifr.pilot_readback.contains("4210"));

    // Runway incursion alert when occupying runway on ground without clearance
    let rwy = ap.primary_runway();
    let mid_rwy = DVec3::new(
        0.5 * (rwy.end_a.threshold_north_m + rwy.end_b.threshold_north_m),
        0.5 * (rwy.end_a.threshold_east_m + rwy.end_b.threshold_east_m),
        -ap.elevation_m,
    );
    let inc = mgr.check_ownship_runway_incursion(mid_rwy, true, false);
    assert!(inc.active);

    // TCAS head-on conflict triggers Resolution Advisory
    let first = &mgr.traffic[0];
    let headon_pos = first.pos_ned_m + first.vel_ned_mps.normalized() * 650.0 + DVec3::new(0.0, 0.0, 40.0);
    let headon_vel = -first.vel_ned_mps;
    let tcas = evaluate_tcas(headon_pos, headon_vel, &mgr.traffic);
    assert!(matches!(
        tcas.level,
        TcasLevel::ResolutionClimbRa | TcasLevel::ResolutionDescendRa | TcasLevel::TrafficAdvisoryTa
    ));

    let vec_cmd = compute_tracon_approach_vector(
        "N172WD",
        &ap,
        &rwy.end_a,
        DVec3::new(rwy.end_a.threshold_north_m - 10_000.0, rwy.end_a.threshold_east_m + 3500.0, -900.0),
        true,
    );
    assert!(vec_cmd.clearance_phraseology.contains("N172WD"));
    let sep = evaluate_terminal_separation(&[DVec3::new(0.0, 0.0, -1000.0), DVec3::new(400.0, 0.0, -1000.0)]);
    assert!(sep.loss_of_separation);
}
