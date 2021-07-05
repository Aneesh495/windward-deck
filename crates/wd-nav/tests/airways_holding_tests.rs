use wd_aircraft::get_aircraft_by_id;
use wd_math::{GeoPoint, WindField};
use wd_nav::*;
use wd_scenery::{get_airport_by_icao, TimeOfDayPreset, WeatherCondition, WeatherPreset};

#[test]
fn multi_region_airway_solver_plans_across_shipped_regions_with_reserve_check() {
    let net = AirwayNetwork::build_catalog();
    let turboprop = get_aircraft_by_id("wd208_caravaner").unwrap();
    let meridian = get_aircraft_by_id("wd750_meridian").unwrap();
    let wind = WindField::default();

    let pnw_to_bay = net
        .plan_airway_route("KPAE", "KSQL", 11000.0, 155.0, &turboprop, &wind)
        .expect("route KPAE -> KSQL must solve");
    assert!(pnw_to_bay.flight_plan.total_distance_nm > 450.0);
    assert!(!pnw_to_bay.airway_hops.is_empty());
    assert!(pnw_to_bay.magnetic_variation_dep_deg > 10.0);

    let bay_to_aspen = net
        .plan_airway_route("KSQL", "KASE", 28000.0, 390.0, &meridian, &wind)
        .expect("route KSQL -> KASE must solve");
    assert!(bay_to_aspen.flight_plan.total_distance_nm > 600.0);
    assert!(bay_to_aspen.fuel_sufficient);
}

#[test]
fn holding_pattern_entries_dme_arc_and_atis_work_per_aim_rules() {
    let dme_fix = GeoPoint::new(47.90, -122.28, 1500.0).unwrap();
    let hold = HoldingPatternSpec {
        fix_ident: "PAE".into(),
        fix_position: dme_fix,
        inbound_course_deg: 360.0, // outbound = 180
        leg_time_min: 1.0,
        turn_direction: HoldTurnDirection::RightStandard,
        altitude_ft: 5000.0,
    };
    assert_eq!(hold.classify_entry(360.0), HoldEntryProcedure::Direct);
    assert_eq!(hold.classify_entry(215.0), HoldEntryProcedure::Teardrop);
    assert_eq!(hold.classify_entry(140.0), HoldEntryProcedure::Parallel);

    let g = hold.build_guidance(215.0, 110.0, 180.0, 20.0);
    assert_eq!(g.racetrack_waypoints.len(), 5);
    assert!(g.wind_corrected_outbound_time_s > 60.0);

    let (steer, err) = compute_dme_arc_steer_deg(
        dme_fix,
        GeoPoint::new(48.066, -122.28, 1500.0).unwrap(), // ~10 NM north
        10.0,
        true,
    );
    assert!((steer - 90.0).abs() < 12.0, "expected easterly tangent on North radial, got {}", steer);
    assert!(err.abs() < 0.5);

    let ap = get_airport_by_icao("KASE").unwrap();
    let wx = WeatherCondition::from_presets(WeatherPreset::CrosswindGusts, TimeOfDayPreset::Noon, 156.0);
    let atis = AtisBroadcast::generate(&ap, &wx, 1, &["LLWAS ACTIVE".into()]);
    assert_eq!(atis.info_letter, "BRAVO");
    assert!(atis.spoken_script.contains("INFORMATION BRAVO"));
    assert!(atis.spoken_script.contains("LLWAS ACTIVE"));
}
