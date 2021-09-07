//! Optical precipitation visibility attenuation, icing probability, and storm cell density.

use serde::{Deserialize, Serialize};
use wd_math::AtmosphereSample;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IcingSeverity {
    None,
    Trace,
    Light,
    Moderate,
    Severe,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IcingAssessment {
    pub severity: IcingSeverity,
    pub oat_c: f64,
    pub in_visible_moisture: bool,
    pub accumulation_rate_norm_per_s: f64,
}

pub fn evaluate_icing_hazard(
    atm: &AtmosphereSample,
    in_cloud_or_precip: bool,
    liquid_water_content_gm3: f64,
) -> IcingAssessment {
    let oat_c = atm.temp_k - 273.15;
    if !in_cloud_or_precip || oat_c > 2.0 || oat_c < -26.0 {
        return IcingAssessment {
            severity: IcingSeverity::None,
            oat_c,
            in_visible_moisture: in_cloud_or_precip,
            accumulation_rate_norm_per_s: 0.0,
        };
    }

    // Peak supercooled droplet icing between -12 C and -2 C
    let temp_weight = if (-12.0..=-2.0).contains(&oat_c) {
        1.0
    } else if oat_c > -2.0 {
        ((2.0 - oat_c) / 4.0).clamp(0.1, 1.0)
    } else {
        ((oat_c + 26.0) / 14.0).clamp(0.1, 1.0)
    };
    let intensity = (liquid_water_content_gm3 * temp_weight).clamp(0.0, 2.0);
    let severity = if intensity > 1.1 {
        IcingSeverity::Severe
    } else if intensity > 0.65 {
        IcingSeverity::Moderate
    } else if intensity > 0.30 {
        IcingSeverity::Light
    } else if intensity > 0.05 {
        IcingSeverity::Trace
    } else {
        IcingSeverity::None
    };

    IcingAssessment {
        severity,
        oat_c,
        in_visible_moisture: true,
        accumulation_rate_norm_per_s: intensity * 0.014,
    }
}

/// Computes optical Runway Visual Range (RVR, meters) given fog extinction and rain intensity.
pub fn compute_runway_visual_range_m(
    base_visibility_m: f32,
    rain_intensity: f32,
    runway_lights_on: bool,
) -> f64 {
    let rain_factor = 1.0 / (1.0 + rain_intensity.max(0.0) * 1.45);
    let light_boost = if runway_lights_on { 1.18 } else { 1.0 };
    (base_visibility_m as f64 * rain_factor as f64 * light_boost).clamp(150.0, 16_093.0)
}
