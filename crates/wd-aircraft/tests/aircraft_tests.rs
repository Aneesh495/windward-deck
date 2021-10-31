use wd_aircraft::*;

#[test]
fn all_six_aircraft_validate_and_generate_valid_gltf() {
    let fleet = all_aircraft();
    assert_eq!(fleet.len(), 6);
    for spec in &fleet {
        spec.validate().expect("shipped aircraft must validate");
        let gltf_asset = GltfAsset::generate_for_aircraft(spec).expect("glTF generation must succeed");
        assert!(!gltf_asset.parts.is_empty());
        let doc = gltf_asset.to_gltf_document();
        GltfAsset::validate_gltf_document(&doc).expect("glTF 2.0 validation must pass");
    }
}

#[test]
fn invalid_aircraft_config_is_rejected_before_mutation() {
    let mut bad = ShippedAircraftId::Wd172Skycrest.build();
    bad.schema_version.major = 99;
    assert!(matches!(
        bad.validate(),
        Err(AircraftError::UnsupportedVersion { found: 99, expected: 1 })
    ));

    let mut bad_inertia = ShippedAircraftId::Wd22Sparrowhawk.build();
    bad_inertia.mass.ixx_kgm2 = -5.0;
    assert!(bad_inertia.validate().is_err());

    let mut missing_rotor = ShippedAircraftId::Wd412Alpine.build();
    missing_rotor.rotor = None;
    assert!(missing_rotor.validate().is_err());
}

#[test]
fn powerplant_thermal_limits_evaluate_across_all_families() {
    for spec in all_aircraft() {
        let cruise = evaluate_engine_thermal_state(&spec, 0.72, 15.0, 120.0, 0.90);
        assert_eq!(cruise.health_band, EngineHealthBand::NormalGreenArc);
        if spec.family != AircraftFamily::Glider {
            let overtemp = evaluate_engine_thermal_state(&spec, 1.15, 42.0, 45.0, 0.75);
            assert!(overtemp.egt_or_itt_c > cruise.egt_or_itt_c);
        }
    }
}
