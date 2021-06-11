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
}
