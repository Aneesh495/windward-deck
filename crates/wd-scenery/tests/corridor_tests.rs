use wd_scenery::{
    get_airport_by_icao, AirspaceClass, CorridorWorld, HardwareProfileTier,
    HardwareSpecRecommendation,
};
use wd_sim::TerrainSurfaceQuery;

#[test]
fn multi_airport_corridor_exceeds_150km_and_preserves_runway_elevations_and_seams() {
    let kpae = get_airport_by_icao("KPAE").unwrap();
    let kase = get_airport_by_icao("KASE").unwrap();
    let corridor = CorridorWorld::between_airports(kpae.clone(), kase.clone());
    assert!(corridor.corridor_length_m > 180_000.0);

    // Sample departure and destination runway elevations along corridor projection
    let dep_sample = corridor.sample_ned(0.0, 0.0);
    assert!((dep_sample.elevation_m - kpae.primary_runway().elevation_m).abs() < 0.25);

    let dst_n = corridor.dst_center_ned_m[0];
    let dst_e = corridor.dst_center_ned_m[1];
    let dst_sample = corridor.sample_ned(dst_n, dst_e);
    assert!((dst_sample.elevation_m - kase.primary_runway().elevation_m).abs() < 0.25);

    // Airspace shelves active above departure airport
    let vols = corridor.active_airspaces_at(0.0, 0.0, kpae.elevation_m + 300.0);
    assert!(vols.iter().any(|v| v.class == AirspaceClass::ClassD));

    // Check continuity along mid-corridor blend
    for i in 0..40 {
        let f = i as f64 / 39.0;
        let n = dst_n * f;
        let e = dst_e * f;
        let s1 = corridor.sample_ned(n, e);
        let s2 = corridor.sample_ned(n + 5.0, e + 5.0);
        assert!(s1.elevation_m.is_finite());
        assert!((s1.elevation_m - s2.elevation_m).abs() < 25.0);
    }

    let hw = HardwareSpecRecommendation::published_profiles();
    assert_eq!(hw.len(), 2);
    assert_eq!(hw[0].tier, HardwareProfileTier::MinimumCpuSoftOrEntryGpu);
    assert_eq!(hw[1].tier, HardwareProfileTier::PreferredHardwareGpu);

    let world = wd_scenery::SceneryWorld::for_airport(kpae);
    let chart = wd_scenery::render_sectional_chart_rgba(
        &world,
        Some(&corridor),
        wd_math::DVec3::ZERO,
        wd_math::DVec3::new(300.0, 200.0, -500.0),
        145.0,
        &[wd_math::DVec3::ZERO, wd_math::DVec3::new(300.0, 200.0, -500.0)],
        &wd_scenery::ChartRenderOptions::default(),
    );
    assert_eq!(chart.rgba.len(), 384 * 384 * 4);
}
