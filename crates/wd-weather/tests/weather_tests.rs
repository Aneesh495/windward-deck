use wd_aircraft::get_aircraft_by_id;
use wd_math::{AtmosphereState, DVec3, WindField};
use wd_nav::AirwayNetwork;
use wd_scenery::{get_airport_by_icao, RegionId, SceneryWorld, TimeOfDayPreset, WeatherCondition, WeatherPreset};
use wd_weather::*;

#[test]
fn spatial_winds_aloft_soaring_lift_and_route_bulletins_work() {
    let grid = SpatialWeatherField::from_surface(260.0, 12.0, 22.0, AtmosphereState::default());
    assert!(grid.freezing_level_ft() > 6000.0);
    let w_low = grid.sample_wind_ned(DVec3::new(0.0, 0.0, -500.0), 500.0, 0.0);
    let w_high = grid.sample_wind_ned(DVec3::new(0.0, 0.0, -9000.0), 9000.0, 0.0);
    assert!(w_high.x.hypot(w_high.y) > w_low.x.hypot(w_low.y));

    let kase = get_airport_by_icao("KASE").unwrap();
    let world = SceneryWorld::for_airport(kase);
    let lift = sample_soaring_vertical_velocity(&world, DVec3::new(3500.0, 3500.0, -3200.0), w_low, 400.0, 48.0, 0.2);
    assert!(lift.total_vertical_air_mps.is_finite());

    let wx = WeatherCondition::from_presets(WeatherPreset::RainMist, TimeOfDayPreset::Morning, 156.0);
    let rvr = compute_runway_visual_range_m(wx.visibility_m, wx.rain_intensity, true);
    assert!(rvr > 150.0 && rvr < 16_000.0);

    let net = AirwayNetwork::build_catalog();
    let ac = get_aircraft_by_id("wd208_caravaner").unwrap();
    let plan = net
        .plan_airway_route("KPAE", "KASE", 15000.0, 165.0, &ac, &WindField::default())
        .unwrap();
    let brief = brief_route_weather(&plan.flight_plan, RegionId::RockyMountainAlpine, &wx);
    assert!(!brief.active_bulletins.is_empty());

    let mwave = sample_mountain_wave_field(
        RegionId::RockyMountainAlpine,
        DVec3::new(2200.0, 1600.0, -3400.0),
        38.0,
        &world,
    );
    assert_eq!(mwave.severity, MountainWaveSeverity::SevereMountainWave);

    let cells = build_radar_weather_cells(RegionId::PacificNorthwest, 0.85);
    assert_eq!(cells.len(), 2);
    let dbz = sample_radar_dbz_at(&cells, DVec3::new(14_500.0, 8_200.0, -3000.0));
    assert!(dbz > 40.0);
}
