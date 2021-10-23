use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_math::{DVec3, GeoPoint, WindField};
use wd_nav::*;
use wd_scenery::get_airport_by_icao;

#[test]
fn vor_and_ils_cdi_glideslope_and_flight_plan_work_across_regions() {
    let kpae = get_airport_by_icao("KPAE").unwrap();
    let frame = kpae.tangent_frame();
    let rwy = kpae.primary_runway();

    // Position 2 NM prior to IPAE antenna on 3-degree glideslope
    let hdg = rwy.end_a.heading_true_deg.to_radians();
    let n = -hdg.cos() * 3704.0;
    let e = -hdg.sin() * 3704.0;
    let alt_m = kpae.elevation_m + 3704.0 * 3.0_f64.to_radians().tan();
    let ac_geo = frame.ned_to_geo(DVec3::new(n, e, -alt_m));

    let mut stack = NavComRadioStack::default();
    stack.tune_nav1(109.30, 148.0).unwrap(); // IPAE ILS
    let cdi = stack.evaluate_nav1(ac_geo);
    assert!(cdi.in_range);
    assert_eq!(cdi.tuned_ident.as_deref(), Some("IPAE"));
    assert!(cdi.lateral_deflection_norm.abs() < 0.25, "cdi={:?}", cdi);
    assert!(cdi.glideslope_deflection_norm.unwrap().abs() < 0.35, "cdi={:?} ac_alt={}", cdi, ac_geo.alt_m);

    // Invalid squawk / frequency rejection
    assert!(stack.set_squawk(1289).is_err());
    assert!(stack.tune_nav1(105.0, 0.0).is_err());

    // Flight plan from KPAE -> WN42
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd208Caravaner.as_str()).unwrap();
    let mut fp = FlightPlan::build_regional(
        "KPAE",
        "WN42",
        vec![],
        4500.0,
        145.0,
        &spec,
        &WindField::default(),
    )
    .unwrap();
    assert!(fp.total_distance_nm > 10.0);
    let prog = fp.update_progress(GeoPoint::new(47.9063, -122.2816, 200.0).unwrap(), 145.0).unwrap();
    assert!(prog.dist_to_next_nm > 10.0);

    let procs = procedures_for_airport("KASE");
    assert_eq!(procs.len(), 2);

    let tod = wd_nav::compute_vnav_tod(18_000.0, 8_000.0, 240.0, 3.0);
    assert!(tod.top_of_descent_dist_before_fix_nm > 30.0 && tod.top_of_descent_dist_before_fix_nm < 36.0);
    assert!(tod.required_vsi_fpm < -1100.0);

    let opt = wd_nav::optimize_cruise_altitude(&spec, 250.0, 180.0, &WindField::default(), &wd_math::AtmosphereState::default());
    assert!(!opt.is_empty());

    let p0 = GeoPoint::new(47.90, -122.28, 0.0).unwrap();
    let p1 = GeoPoint::new(48.90, -122.28, 0.0).unwrap();
    let ac = GeoPoint::new(48.40, -122.28, 1000.0).unwrap();
    let rnp = wd_nav::evaluate_rnp_containment(p0, p1, ac, 0.3);
    assert!(!rnp.rnp_alert);
}
