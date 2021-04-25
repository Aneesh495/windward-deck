use wd_math::*;

#[test]
fn quaternion_euler_roundtrip_and_rotation() {
    let euler = EulerAngles::from_deg(25.0, -10.0, 135.0);
    let q = DQuat::from_euler(euler);
    let back = q.to_euler();
    assert!((back.roll - euler.roll).abs() < 1e-9);
    assert!((back.pitch - euler.pitch).abs() < 1e-9);
    assert!((back.yaw - euler.yaw).abs() < 1e-9);

    let v = DVec3::new(10.0, -3.5, 2.0);
    let world = q.rotate_body_to_world(v);
    let body = q.rotate_world_to_body(world);
    assert!((body - v).length() < 1e-9);
}

#[test]
fn wgs84_and_local_tangent_roundtrip() {
    let kpae = GeoPoint::new(47.9063, -122.2816, 184.7).unwrap();
    let frame = LocalTangentFrame::new(kpae);
    let ksql = GeoPoint::new(37.5119, -122.2495, 1.8).unwrap();

    let ned = frame.geo_to_ned(ksql);
    let recovered = frame.ned_to_geo(ned);
    assert!((recovered.lat_deg - ksql.lat_deg).abs() < 1e-5);
    assert!((recovered.lon_deg - ksql.lon_deg).abs() < 1e-5);
    assert!((recovered.alt_m - ksql.alt_m).abs() < 0.05);
}

#[test]
fn rebase_frame_prevents_float_drift() {
    let mut rebase = RebaseFrame::new(4096);
    let far = DVec3::new(125_432.25, -88_123.75, -1500.0);
    assert!(rebase.update_for_position(far));
    let local = rebase.local_ned(far);
    assert!(local.x.abs() <= 4096.0);
    assert!(local.y.abs() <= 4096.0);
    assert_eq!(rebase.rebase_count, 1);
}

#[test]
fn isa_atmosphere_sea_level_and_tropopause() {
    let atm = AtmosphereState::default();
    let sl = atm.sample(0.0);
    assert!((sl.temp_k - 288.15).abs() < 1e-6);
    assert!((sl.pressure_pa - 101_325.0).abs() < 1e-3);
    assert!((sl.density_kgm3 - 1.225).abs() < 1e-3);

    let trop = atm.sample(11_000.0);
    assert!((trop.temp_k - 216.65).abs() < 1e-3);
    assert!((trop.pressure_pa - 22_632.0).abs() < 50.0);
}

#[test]
fn table_validation_rejects_unsorted_and_evaluates_bilinear() {
    assert!(Table1D::new("bad", vec![0.0, 2.0, 1.0], vec![1.0, 2.0, 3.0], ExtrapolationMode::Clamp).is_err());

    let t2 = Table2D::new(
        "cl",
        vec![0.0, 10.0],
        vec![0.0, 1.0],
        vec![0.2, 0.8, 1.2, 1.8],
        ExtrapolationMode::Clamp,
    )
    .unwrap();
    let mid = t2.eval(5.0, 0.5);
    assert!((mid - 1.0).abs() < 1e-9);
}
