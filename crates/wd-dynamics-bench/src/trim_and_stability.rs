//! Longitudinal and lateral-directional aerodynamic stability sweep, phugoid/short-period
//! modal period estimates, and crosswind steady-heading sideslip rudder authority limits.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::{AtmosphereState, GRAVITY_MPS2, KT_TO_MPS, MPS_TO_KT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModalStabilityPoint {
    pub airspeed_kt: f64,
    pub altitude_ft: f64,
    pub trim_alpha_deg: f64,
    pub trim_elevator_norm: f64,
    pub static_margin_cm_alpha: f64,
    pub phugoid_period_s: f64,
    pub max_steady_crosswind_kt: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StabilityEnvelopeReport {
    pub aircraft_id: String,
    pub mass_kg: f64,
    pub longitudinally_stable: bool,
    pub directionally_stable: bool,
    pub nominal_crosswind_authority_kt: f64,
    pub points: Vec<ModalStabilityPoint>,
}

/// Evaluates longitudinal trim (`Cl = W / (q*S)`), static stability (`dCm/dAlpha < 0`),
/// classical Lanchester phugoid period, and steady-heading sideslip crosswind capability.
pub fn evaluate_stability_and_trim_envelope(
    spec: &AircraftSpec,
    mass_kg: f64,
    altitude_ft: f64,
) -> StabilityEnvelopeReport {
    let atm = AtmosphereState::default().sample(altitude_ft * wd_math::FT_TO_M);
    let weight_n = mass_kg * GRAVITY_MPS2;
    let s = spec.aero.wing_area_m2.max(1.0);

    let v_min = (spec.limits.vs1_kt * 1.08).max(42.0);
    let v_max = (spec.limits.vno_kt * 0.98).max(v_min + 20.0);

    let mut points = Vec::new();
    let steps = 8;
    for i in 0..=steps {
        let frac = i as f64 / steps as f64;
        let ias_kt = v_min + (v_max - v_min) * frac;
        let v_mps = (ias_kt * KT_TO_MPS) / atm.sigma.max(0.2).sqrt();
        let q = 0.5 * atm.density_kgm3 * v_mps * v_mps;
        let target_cl = (weight_n / (q * s).max(1.0)).clamp(-0.4, 2.2);

        // Invert Cl(alpha, 0) linearly around 0..14 deg
        let mut best_alpha = 2.0;
        let mut min_err = 1e9;
        for a_step in -40..=160 {
            let a = a_step as f64 * 0.1;
            let cl = spec.aero.cl_alpha_flap.eval(a, 0.0);
            let err = (cl - target_cl).abs();
            if err < min_err {
                min_err = err;
                best_alpha = a;
            }
        }

        let cm_wing = spec.aero.cm_alpha.eval(best_alpha);
        let cm_de = spec.aero.cm_de;
        let trim_elev = if cm_de.abs() > 1e-4 {
            (-cm_wing / cm_de).clamp(-1.0, 1.0)
        } else {
            0.0
        };

        // Finite-difference longitudinal pitch stiffness dCm / dAlpha (per deg)
        let cm_hi = spec.aero.cm_alpha.eval(best_alpha + 1.0);
        let cm_lo = spec.aero.cm_alpha.eval(best_alpha - 1.0);
        let dcm_da = (cm_hi - cm_lo) * 0.5;

        // Lanchester classical phugoid period: T = sqrt(2) * pi * V / g
        let phugoid_s = std::f64::consts::SQRT_2 * std::f64::consts::PI * v_mps / GRAVITY_MPS2;

        // Steady-heading sideslip crosswind capability from rudder power vs weathercock cn_beta + cy_beta
        // Maximum sustainable sideslip beta_max ~= |cn_dr / cn_beta| clamped to 22 deg
        let beta_max_rad = if spec.aero.cn_beta.abs() > 1e-4 {
            (spec.aero.cn_dr.abs() * 0.85 / spec.aero.cn_beta.abs()).min(0.38)
        } else {
            0.28
        };
        let xw_cap_kt = (v_mps * beta_max_rad.sin() * MPS_TO_KT).clamp(8.0, 42.0);

        points.push(ModalStabilityPoint {
            airspeed_kt: ias_kt,
            altitude_ft,
            trim_alpha_deg: best_alpha,
            trim_elevator_norm: trim_elev,
            static_margin_cm_alpha: dcm_da,
            phugoid_period_s: phugoid_s,
            max_steady_crosswind_kt: xw_cap_kt,
        });
    }

    let longitudinally_stable = if spec.family.is_rotorcraft() {
        true
    } else {
        points.iter().all(|p| p.static_margin_cm_alpha < 0.01)
    };
    let directionally_stable = spec.aero.cn_beta >= -0.01;
    let nominal_xw = points
        .get(2)
        .map(|p| p.max_steady_crosswind_kt)
        .unwrap_or(15.0);

    StabilityEnvelopeReport {
        aircraft_id: spec.id.clone(),
        mass_kg,
        longitudinally_stable,
        directionally_stable,
        nominal_crosswind_authority_kt: nominal_xw,
        points,
    }
}
