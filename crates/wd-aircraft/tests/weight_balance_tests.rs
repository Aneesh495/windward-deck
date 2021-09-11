use wd_aircraft::{
    all_aircraft, compute_performance_card, get_aircraft_by_id, WeightBalanceManifest,
};
use wd_math::AtmosphereState;

#[test]
fn default_weight_and_balance_legal_for_all_six_aircraft_and_detects_aft_overload() {
    for spec in all_aircraft() {
        let manifest = WeightBalanceManifest::default_for_aircraft(&spec);
        let fuel_frac = spec.fuel.default_fraction;
        let eval = manifest.evaluate(
            &spec,
            spec.fuel.left_capacity_kg * fuel_frac,
            spec.fuel.right_capacity_kg * fuel_frac,
            spec.fuel.aux_capacity_kg * fuel_frac,
        );
        assert!(
            eval.flight_legal,
            "default manifest for {} not flight_legal: {:?}",
            spec.id, eval.alerts
        );
    }

    let skycrest = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut bad = WeightBalanceManifest::default_for_aircraft(&skycrest);
    bad.set_station_mass("rear_pax", 160.0);
    bad.set_station_mass("baggage", 54.0);
    let bad_eval = bad.evaluate(&skycrest, 80.0, 80.0, 0.0);
    assert!(!bad_eval.flight_legal);
    assert!(!bad_eval.alerts.is_empty());
}

#[test]
fn high_density_altitude_increases_takeoff_roll_and_reduces_hover_margin() {
    let skycrest = get_aircraft_by_id("wd172_skycrest").unwrap();
    let alpine = get_aircraft_by_id("wd412_alpine").unwrap();
    let atm = AtmosphereState::default();
    let sl = atm.sample(0.0);
    let high = atm.sample(2400.0);

    let perf_sl = compute_performance_card(&skycrest, skycrest.mass.max_takeoff_mass_kg, &sl, 0.0, 0.0);
    let perf_hi = compute_performance_card(&skycrest, skycrest.mass.max_takeoff_mass_kg, &high, 0.0, 0.0);
    assert!(perf_hi.takeoff_ground_roll_m > perf_sl.takeoff_ground_roll_m * 1.25);
    assert!(perf_hi.estimated_roc_fpm < perf_sl.estimated_roc_fpm);

    let heli_sl = compute_performance_card(&alpine, alpine.mass.max_takeoff_mass_kg, &sl, 0.0, 0.0);
    let heli_hi = compute_performance_card(&alpine, alpine.mass.max_takeoff_mass_kg, &high, 0.0, 0.0);
    assert!(heli_hi.hover_oge_margin_pct.unwrap() < heli_sl.hover_oge_margin_pct.unwrap());

    for spec in all_aircraft() {
        let livs = wd_aircraft::liveries_for_aircraft(&spec);
        assert!(!livs.is_empty());
        assert!(!livs[0].placard_limitations.is_empty());
        let detail = wd_aircraft::generate_airframe_detail_parts(&spec);
        assert_eq!(detail.len(), 3);
    }
}
