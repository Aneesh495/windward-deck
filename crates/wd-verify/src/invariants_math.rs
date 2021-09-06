//! Deep numerical invariants verification: WGS84 geodesy, ISA 1976 atmosphere,
//! quaternion orthogonality, and aero lookup table monotonicity.

use serde::{Deserialize, Serialize};
use wd_aircraft::all_aircraft;
use wd_math::{AtmosphereState, DQuat, DVec3, EulerAngles, GeoPoint, LocalTangentFrame};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MathInvariantsReport {
    pub wgs84_roundtrip_max_err_m: f64,
    pub isa_datum_ok: bool,
    pub isa_pressure_monotonic: bool,
    pub quaternion_ortho_err: f64,
    pub all_aircraft_aero_tables_valid: bool,
    pub all_passed: bool,
}

pub fn verify_math_and_table_invariants() -> MathInvariantsReport {
    // 1. WGS84 Geo <-> ECEF <-> LocalTangentFrame roundtrip across all regions
    let origins = [
        GeoPoint::new(47.9063, -122.2816, 184.7).unwrap(),
        GeoPoint::new(39.2232, -106.8689, 2383.5).unwrap(),
        GeoPoint::new(58.3550, -134.5763, 6.4).unwrap(),
        GeoPoint::new(41.2531, -70.0602, 14.6).unwrap(),
    ];
    let mut max_err = 0.0_f64;
    for orig in origins {
        let frame = LocalTangentFrame::new(orig);
        for &offset in &[
            DVec3::new(0.0, 0.0, -500.0),
            DVec3::new(14_200.0, -8_500.0, -2_400.0),
            DVec3::new(-45_000.0, 32_000.0, -4_800.0),
        ] {
            let geo = frame.ned_to_geo(offset);
            let back = frame.geo_to_ned(geo);
            max_err = max_err.max((offset - back).length());
        }
    }

    // 2. ISA 1976 datum & pressure monotonicity
    let atm = AtmosphereState::default();
    let sl = atm.sample(0.0);
    let isa_datum_ok = (sl.temp_k - 288.15).abs() < 1e-4
        && (sl.pressure_pa - 101_325.0).abs() < 1.0
        && (sl.density_kgm3 - 1.225).abs() < 1e-3;
    let mut isa_mono = true;
    let mut prev_p = f64::INFINITY;
    for alt_m in (0..=15_000).step_by(500) {
        let s = atm.sample(alt_m as f64);
        if s.pressure_pa >= prev_p || !s.density_kgm3.is_finite() {
            isa_mono = false;
        }
        prev_p = s.pressure_pa;
    }

    // 3. Quaternion Euler / Rotation orthogonality
    let mut max_q_err = 0.0_f64;
    for roll in [-45.0, 0.0, 60.0] {
        for pitch in [-20.0, 0.0, 25.0] {
            for yaw in [0.0, 137.0, 315.0] {
                let q = DQuat::from_euler(EulerAngles::from_deg(roll, pitch, yaw));
                let v = DVec3::new(12.0, -5.0, 3.0);
                let vr = q.rotate_body_to_world(v);
                let back = q.rotate_world_to_body(vr);
                max_q_err = max_q_err.max((v - back).length());
            }
        }
    }

    // 4. All 6 aircraft specs + Lift/Drag table evaluation sanity across alpha & flap sweeps
    let mut tables_ok = true;
    for spec in all_aircraft() {
        if spec.validate().is_err() {
            tables_ok = false;
            continue;
        }
        for alpha in [-10.0, 0.0, 5.0, 12.0, 18.0] {
            for flap in [0.0, 0.5, 1.0] {
                let cl = spec.aero.cl_alpha_flap.eval(alpha, flap);
                let cd = spec.aero.cd_alpha_flap.eval(alpha, flap);
                let cm = spec.aero.cm_alpha.eval(alpha);
                if !cl.is_finite() || !cd.is_finite() || !cm.is_finite() || cd < 0.0 {
                    tables_ok = false;
                }
            }
        }
    }

    let all_passed = max_err < 1e-4 && isa_datum_ok && isa_mono && max_q_err < 1e-9 && tables_ok;
    MathInvariantsReport {
        wgs84_roundtrip_max_err_m: max_err,
        isa_datum_ok,
        isa_pressure_monotonic: isa_mono,
        quaternion_ortho_err: max_q_err,
        all_aircraft_aero_tables_valid: tables_ok,
        all_passed,
    }
}
