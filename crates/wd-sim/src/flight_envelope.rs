//! Structural V-n load-factor envelope monitor, corner-speed calculator, rotorcraft
//! retreating-blade advance ratio checker, and runway landing distance audit.

use crate::state::SimTelemetry;
use serde::{Deserialize, Serialize};
use wd_aircraft::{AircraftSpec, FlightManual};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EnvelopeStatus {
    Normal,
    CautionHighLoad,
    CautionApproachStallOrVrs,
    CautionHvAvoidZone,
    ExceededStructuralLimit,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EnvelopeAssessment {
    pub status: EnvelopeStatus,
    pub v_a_corner_kt: f64,
    pub pos_load_margin_g: f64,
    pub neg_load_margin_g: f64,
    pub stall_margin_kt: f64,
    pub rotor_advance_ratio_mu: Option<f64>,
    pub glide_radius_nm: f64,
    pub in_hv_avoid_zone: bool,
    pub advisories: Vec<String>,
}

pub fn evaluate_flight_envelope(
    spec: &AircraftSpec,
    manual: &FlightManual,
    tel: &SimTelemetry,
    current_mass_kg: f64,
) -> EnvelopeAssessment {
    let mass_ratio = (current_mass_kg / spec.mass.max_takeoff_mass_kg).clamp(0.55, 1.15);
    let v_a = manual.maneuvering_va_kt * mass_ratio.sqrt();
    let stall_kt = spec.limits.vs1_kt * mass_ratio.sqrt();
    let stall_margin_kt = if tel.on_ground { 99.0 } else { tel.ias_kt - stall_kt };

    let pos_margin = spec.limits.max_g_pos - tel.load_factor_g;
    let neg_margin = tel.load_factor_g - spec.limits.max_g_neg;
    let mu = spec.rotor.as_ref().map(|r| {
        let tas_mps = tel.tas_kt * 0.514444;
        let omega = (r.nominal_rpm * (tel.rotor_rpm_pct / 100.0) * std::f64::consts::TAU / 60.0)
            .max(10.0);
        tas_mps / (omega * r.main_rotor_radius_m)
    });

    let in_hv = !tel.on_ground && manual.is_inside_hv_avoid_zone(tel.ias_kt, tel.altitude_agl_ft);
    let glide_nm = manual.max_glide_range_nm(tel.altitude_agl_ft);

    let mut advisories = Vec::new();
    let mut status = EnvelopeStatus::Normal;

    if pos_margin < 0.0 || neg_margin < 0.0 {
        status = EnvelopeStatus::ExceededStructuralLimit;
        advisories.push(format!(
            "Load factor {:.2} G exceeded limit ({:.1}/{:.1} G).",
            tel.load_factor_g, spec.limits.max_g_pos, spec.limits.max_g_neg
        ));
    } else if pos_margin < 0.55 || tel.overspeed_warning {
        status = EnvelopeStatus::CautionHighLoad;
        advisories.push("Approaching structural G or VNO/VNE airspeed limit.".into());
    } else if tel.stall_warning || tel.vrs_warning || tel.low_rotor_rpm_warning {
        status = EnvelopeStatus::CautionApproachStallOrVrs;
        advisories.push("Aerodynamic stall, VRS, or low rotor RPM boundary active.".into());
    } else if in_hv {
        status = EnvelopeStatus::CautionHvAvoidZone;
        advisories.push("Operating inside rotorcraft Height-Velocity avoid curve.".into());
    }

    if let Some(m) = mu {
        if m > 0.36 {
            advisories.push(format!("High rotor advance ratio mu={:.2}; monitor retreating blade stall.", m));
        }
    }

    EnvelopeAssessment {
        status,
        v_a_corner_kt: v_a,
        pos_load_margin_g: pos_margin,
        neg_load_margin_g: neg_margin,
        stall_margin_kt,
        rotor_advance_ratio_mu: mu,
        glide_radius_nm: glide_nm,
        in_hv_avoid_zone: in_hv,
        advisories,
    }
}
