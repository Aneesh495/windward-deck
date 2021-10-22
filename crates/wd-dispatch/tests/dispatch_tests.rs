use wd_dispatch::*;
use wd_scenery::WeatherPreset;

#[test]
fn dispatch_release_auto_loader_and_icao_fpl_work_across_regions() {
    let rel = build_dispatch_release(
        "wd750_meridian",
        "KPAE",
        "PAJN",
        28_000.0,
        2400.0,
        0.92,
        WeatherPreset::ScatteredClouds,
    )
    .unwrap();
    assert!(rel.release_approved, "expected KPAE->PAJN jet release approved: {:?}", rel.rejection_reasons);
    assert!(rel.loading.evaluation.flight_legal);
    let fpl = format_icao_fpl("N750MR", &rel, "SDG");
    assert!(fpl.starts_with("(FPL-N750MR-IS"));
    assert!(fpl.contains("C750/L"));

    // Short waterfront strip KSQL (792 m) should reject heavy Meridian jet landing/takeoff distances cleanly!
    let bad = build_dispatch_release(
        "wd750_meridian",
        "KSQL",
        "KPAE",
        18_000.0,
        2400.0,
        0.90,
        WeatherPreset::RainMist,
    )
    .unwrap();
    assert!(!bad.release_approved);
    assert!(!bad.rejection_reasons.is_empty());

    let spec = wd_aircraft::get_aircraft_by_id("wd750_meridian").unwrap();
    let etp = analyze_diversion_and_etp(&spec, &rel);
    assert!(etp.etp_distance_from_dep_nm > 100.0 && etp.etp_distance_from_dep_nm < etp.route_total_nm);
    assert!(etp.recommended_alternate.is_some());
    let compat = find_compatible_airports(&spec);
    assert!(compat.iter().any(|a| a.icao == "KPAE"));
    assert!(!compat.iter().any(|a| a.icao == "WN42"));
}
