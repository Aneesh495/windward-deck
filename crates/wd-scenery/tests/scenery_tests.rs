use std::collections::HashSet;
use wd_math::DVec3;
use wd_scenery::*;
use wd_sim::TerrainSurfaceQuery;

#[test]
fn six_distinct_regions_and_runway_elevations_match_nasr_data() {
    let airports = all_airports();
    assert!(airports.len() >= 9);
    let regions: HashSet<_> = airports.iter().map(|a| a.region).collect();
    assert_eq!(regions.len(), 6);

    for ap in airports {
        let world = SceneryWorld::for_airport(ap.clone());
        let rwy = ap.primary_runway();
        let sample = world.sample_ned(
            0.5 * (rwy.end_a.threshold_north_m + rwy.end_b.threshold_north_m),
            0.5 * (rwy.end_a.threshold_east_m + rwy.end_b.threshold_east_m),
        );
        assert!((sample.elevation_m - rwy.elevation_m).abs() < 0.05);
        assert!(sample.on_prepared_surface);
    }
}

#[test]
fn terrain_streaming_seams_lru_eviction_and_unloaded_fallback() {
    let ap = get_airport_by_icao("KASE").unwrap();
    let world = SceneryWorld::for_airport(ap);
    let mut streamer = TerrainStreamer::new(StreamingBudget {
        max_cached_tiles: 32,
        max_cache_bytes: 16 * 1024 * 1024,
        max_tile_builds_per_update: 64,
        view_radius_m: 20_000,
    });
    streamer.preload_around(&world, DVec3::new(0.0, 0.0, -2500.0));
    let seam_err = streamer.audit_seam_continuity();
    assert!(seam_err < 1e-3, "seam error too high: {}", seam_err);

    // Move 18 km away -> triggers rebase + LRU evictions + fallback query outside loaded set
    for step in 1..=8 {
        let pos = DVec3::new(step as f64 * 2500.0, step as f64 * 1200.0, -2800.0);
        streamer.update_around(&world, pos);
    }
    assert!(streamer.telemetry.rebase_count >= 1);
    assert!(streamer.telemetry.resident_tiles <= 32);

    let far_elev = streamer.query_loaded_or_fallback(&world, 95_000.0, 82_000.0);
    assert!(far_elev.is_finite());
    assert!(streamer.telemetry.unloaded_fallback_queries >= 1);
}

#[test]
fn papi_glideslope_and_offline_map_rendering() {
    let ap = get_airport_by_icao("KPAE").unwrap();
    let rwy = ap.primary_runway();
    // 1000 m short of PAPI (~700 m before threshold) at 3 deg = ~52.4 m above runway
    let hdg = rwy.end_a.heading_true_deg.to_radians();
    let n = rwy.end_a.threshold_north_m - hdg.cos() * 700.0;
    let e = rwy.end_a.threshold_east_m - hdg.sin() * 700.0;
    let on_gs_alt = rwy.elevation_m + 1000.0 * 3.0_f64.to_radians().tan();
    assert_eq!(
        rwy.evaluate_papi(DVec3::new(n, e, -on_gs_alt)),
        PapiIndication::OnGlideTwoWhiteTwoRed
    );

    let world = SceneryWorld::for_airport(ap);
    let (meta, rgba) = render_offline_map_rgba(
        &world,
        DVec3::ZERO,
        DVec3::new(100.0, 50.0, -300.0),
        163.0,
        &[DVec3::ZERO, DVec3::new(100.0, 50.0, -300.0)],
        6000.0,
        128,
        128,
        OfflineMapStyle::SectionalHypsometric,
    );
    assert_eq!(rgba.len(), 128 * 128 * 4);
    assert!(meta.max_elev_m >= meta.min_elev_m);
}

#[test]
fn metar_roundtrip_and_airport_props_windsock_clear_of_runway() {
    let ap = get_airport_by_icao("KPAE").unwrap();
    let wx = WeatherCondition::from_presets(
        WeatherPreset::CrosswindGusts,
        TimeOfDayPreset::Morning,
        ap.primary_runway().end_a.heading_true_deg,
    );
    let metar = MetarReport::from_weather(&ap, &wx);
    assert_eq!(metar.station_icao, "KPAE");
    let parsed = MetarReport::parse(&metar.raw_text).expect("generated METAR parses cleanly");
    assert_eq!(parsed.wind_dir_deg, metar.wind_dir_deg);
    assert_eq!(parsed.wind_speed_kt, metar.wind_speed_kt);

    let world = SceneryWorld::for_airport(ap.clone());
    let props = world.generate_props();
    assert!(props.iter().any(|p| p.kind == PropKind::WindsockPole));
    assert!(props.iter().any(|p| p.kind == PropKind::Hangar));
    assert!(props.iter().any(|p| p.kind == PropKind::AirportBeacon));

    let rwy = ap.primary_runway();
    for p in &props {
        assert!(!rwy.contains_point(p.north_m as f64, p.east_m as f64, 15.0));
    }

    let calm_pose = world.compute_windsock_pose(270.0, 0.2);
    let stiff_pose = world.compute_windsock_pose(270.0, 12.0);
    assert!(stiff_pose.inflation_angle_rad > calm_pose.inflation_angle_rad);
    let tip = windsock_tip_offset_yup(&stiff_pose, 3.0);
    assert!(tip.x > 1.5, "270-deg wind should blow sock tip East (+x): {:?}", tip);
}

#[test]
fn marine_environment_models_tides_waves_and_offshore_barge() {
    let alaska = MarineEnvironmentState::for_region(RegionId::AlaskaFjord, 24.0, 3.1);
    assert!(alaska.beaufort_scale >= 7);
    assert!(alaska.significant_wave_height_m > 1.5);
    assert!(alaska.barge_helipad_ned.is_some());
    let z0 = alaska.wave_elevation_at(100.0, 200.0, 0.0);
    let z1 = alaska.wave_elevation_at(100.0, 200.0, 2.5);
    assert!((z1 - z0).abs() > 0.05);

    let alpine = MarineEnvironmentState::for_region(RegionId::RockyMountainAlpine, 24.0, 3.1);
    assert_eq!(alpine.significant_wave_height_m, 0.0);
    assert!(alpine.barge_helipad_ned.is_none());
}
