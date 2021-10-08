//! Rotorcraft Momentum-BEMT Hover Power Margin, Altitude Ceiling, and Autorotation Bucket Sweep.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::{AtmosphereState, GRAVITY_MPS2, KT_TO_MPS, PI};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RotorHoverCeilingPoint {
    pub pressure_alt_ft: f64,
    pub oat_c: f64,
    pub power_avail_kw: f64,
    pub power_hover_ige_kw: f64,
    pub power_hover_oge_kw: f64,
    pub can_hover_ige: bool,
    pub can_hover_oge: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutorotationBucketPoint {
    pub ias_kt: f64,
    pub steady_sink_fpm: f64,
    pub glide_ratio: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RotorcraftPerformanceSweep {
    pub aircraft_id: String,
    pub ceiling_sweep: Vec<RotorHoverCeilingPoint>,
    pub max_ige_ceiling_ft: f64,
    pub max_oge_ceiling_ft: f64,
    pub autorotation_bucket: Vec<AutorotationBucketPoint>,
    pub min_sink_ias_kt: f64,
    pub min_sink_fpm: f64,
}

pub fn sweep_rotorcraft_envelope(spec: &AircraftSpec, gross_mass_kg: f64) -> Option<RotorcraftPerformanceSweep> {
    let rotor = spec.rotor.as_ref()?;
    let atm_model = AtmosphereState::default();
    let weight_n = gross_mass_kg * GRAVITY_MPS2;
    let disk_area = PI * rotor.main_rotor_radius_m.powi(2);

    let mut ceiling_sweep = Vec::new();
    let mut max_ige = 0.0_f64;
    let mut max_oge = 0.0_f64;

    for alt_ft in (0..=20_000).step_by(2000) {
        let alt_m = alt_ft as f64 * 0.3048;
        let atm = atm_model.sample(alt_m);
        let p_avail_w = spec.propulsion.max_power_watts
            * atm.sigma.powf(spec.propulsion.altitude_lapse_exp.max(0.60));
        let v_h = (weight_n / (2.0 * atm.density_kgm3 * disk_area)).sqrt();
        let p_ideal = weight_n * v_h;
        let p_profile = p_ideal * 0.22;
        let p_oge = p_ideal * 1.12 + p_profile;
        let p_ige = p_ideal * 0.88 + p_profile;
        let can_ige = p_avail_w >= p_ige;
        let can_oge = p_avail_w >= p_oge;
        if can_ige {
            max_ige = max_ige.max(alt_ft as f64);
        }
        if can_oge {
            max_oge = max_oge.max(alt_ft as f64);
        }
        ceiling_sweep.push(RotorHoverCeilingPoint {
            pressure_alt_ft: alt_ft as f64,
            oat_c: atm.temp_k - 273.15,
            power_avail_kw: p_avail_w / 1000.0,
            power_hover_ige_kw: p_ige / 1000.0,
            power_hover_oge_kw: p_oge / 1000.0,
            can_hover_ige: can_ige,
            can_hover_oge: can_oge,
        });
    }

    // Autorotation sink-rate bucket across forward speeds 15..100 kt
    let sl = atm_model.sample(0.0);
    let v_h_sl = (weight_n / (2.0 * sl.density_kgm3 * disk_area)).sqrt();
    let mut bucket = Vec::new();
    let mut best_sink = f64::INFINITY;
    let mut best_kt = 55.0;

    for kt in (15..=100).step_by(5) {
        let v = kt as f64 * KT_TO_MPS;
        let parasite_drag = 0.5 * sl.density_kgm3 * v * v * (spec.aero.wing_area_m2 * 0.28);
        let induced_ratio = (v_h_sl / (v.hypot(v_h_sl))).powi(2);
        let profile_drag_w = (weight_n * v_h_sl) * 0.28;
        let p_total = parasite_drag * v + (weight_n * v_h_sl) * induced_ratio + profile_drag_w;
        let sink_mps = p_total / weight_n;
        let sink_fpm = sink_mps * 196.8504;
        if sink_fpm < best_sink {
            best_sink = sink_fpm;
            best_kt = kt as f64;
        }
        bucket.push(AutorotationBucketPoint {
            ias_kt: kt as f64,
            steady_sink_fpm: sink_fpm,
            glide_ratio: (v / sink_mps.max(0.5)).max(1.0),
        });
    }

    Some(RotorcraftPerformanceSweep {
        aircraft_id: spec.id.clone(),
        ceiling_sweep,
        max_ige_ceiling_ft: max_ige,
        max_oge_ceiling_ft: max_oge,
        autorotation_bucket: bucket,
        min_sink_ias_kt: best_kt,
        min_sink_fpm: best_sink,
    })
}
