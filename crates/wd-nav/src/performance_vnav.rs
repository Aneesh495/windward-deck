//! Geometric VNAV Top-of-Descent scheduler, winds-aloft optimum flight level solver,
//! and Required Navigation Performance (RNP) cross-track containment monitor.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::{AtmosphereState, GeoPoint, WindField, M_TO_NM};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VnavDescentProfile {
    pub cruise_alt_ft: f64,
    pub target_alt_ft: f64,
    pub glidepath_angle_deg: f64,
    pub top_of_descent_dist_before_fix_nm: f64,
    pub required_vsi_fpm: f64,
    pub estimated_descent_min: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CruiseAltitudeCandidate {
    pub flight_level_ft: f64,
    pub tas_kt: f64,
    pub ground_speed_kt: f64,
    pub specific_range_nm_per_kg: f64,
    pub estimated_trip_fuel_kg: f64,
    pub estimated_ete_min: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RnpContainmentStatus {
    pub cross_track_error_nm: f64,
    pub rnp_limit_nm: f64,
    pub containment_ratio: f64,
    pub rnp_alert: bool,
}

/// Computes Top-of-Descent (TOD) distance and target vertical speed for a geometric descent gradient.
pub fn compute_vnav_tod(
    cruise_alt_ft: f64,
    target_alt_ft: f64,
    ground_speed_kt: f64,
    angle_deg: f64,
) -> VnavDescentProfile {
    let delta_ft = (cruise_alt_ft - target_alt_ft).max(0.0);
    let ang = angle_deg.clamp(1.5, 6.0);
    let tan_ang = ang.to_radians().tan();
    let feet_per_nm = 6076.115 * tan_ang;
    let tod_nm = if feet_per_nm > 1.0 { delta_ft / feet_per_nm } else { 0.0 };
    let gs = ground_speed_kt.max(45.0);
    // Rule-of-thumb exact: VSI (fpm) = GS_nm_per_min * tan(angle) * 6076.115
    let req_vsi = -((gs / 60.0) * feet_per_nm);
    let est_min = if req_vsi.abs() > 10.0 { delta_ft / req_vsi.abs() } else { 0.0 };

    VnavDescentProfile {
        cruise_alt_ft,
        target_alt_ft,
        glidepath_angle_deg: ang,
        top_of_descent_dist_before_fix_nm: tod_nm,
        required_vsi_fpm: req_vsi,
        estimated_descent_min: est_min,
    }
}

/// Searches candidate cruise altitudes to select maximum specific range (NM / kg fuel)
/// accounting for ISA density-altitude TAS gains vs winds-aloft head/tailwind shear.
pub fn optimize_cruise_altitude(
    spec: &AircraftSpec,
    route_dist_nm: f64,
    track_deg: f64,
    wind: &WindField,
    atmosphere: &AtmosphereState,
) -> Vec<CruiseAltitudeCandidate> {
    let ceiling_ft = match spec.family {
        wd_aircraft::AircraftFamily::RegionalJet => 36_000.0,
        wd_aircraft::AircraftFamily::Turboprop => 24_000.0,
        _ => 12_000.0,
    };
    let step_ft = if ceiling_ft >= 24_000.0 { 4000.0 } else { 2000.0 };
    let mut alt = 4000.0;
    let mut out = Vec::new();
    let crs_rad = track_deg.to_radians();

    while alt <= ceiling_ft {
        let sample = atmosphere.sample(alt * wd_math::FT_TO_M);
        let ias_kt = spec.limits.vno_kt.max(85.0) * 0.85;
        let mach_cap = spec.aero.mach_crit * 0.94 * sample.speed_of_sound_mps * wd_math::MPS_TO_KT;
        let tas_kt = (ias_kt / sample.sigma.max(0.18).sqrt()).min(mach_cap.max(ias_kt));

        // Linear wind blend between surface and aloft at 10,000 ft (3,048 m)
        let blend = ((alt * wd_math::FT_TO_M) / 3000.0).clamp(0.0, 1.0);
        let w_dir_rad = (wind.surface_from_deg * (1.0 - blend) + wind.aloft_from_deg * blend).to_radians();
        let w_spd_kt = (wind.surface_speed_mps * (1.0 - blend) + wind.aloft_speed_mps * blend) * wd_math::MPS_TO_KT;

        let headwind_kt = w_spd_kt * (w_dir_rad - crs_rad).cos();
        let gs_kt = (tas_kt - headwind_kt).max(35.0);

        let lapse = sample.sigma.powf(spec.propulsion.altitude_lapse_exp.clamp(0.4, 0.9));
        let fuel_flow_kgph = (spec.propulsion.max_fuel_flow_kgps * 0.65 * 3600.0 * lapse).max(1.0);
        let spec_range = gs_kt / fuel_flow_kgph;
        let ete_min = (route_dist_nm / gs_kt) * 60.0;
        let trip_fuel = (ete_min / 60.0) * fuel_flow_kgph;

        out.push(CruiseAltitudeCandidate {
            flight_level_ft: alt,
            tas_kt,
            ground_speed_kt: gs_kt,
            specific_range_nm_per_kg: spec_range,
            estimated_trip_fuel_kg: trip_fuel,
            estimated_ete_min: ete_min,
        });
        alt += step_ft;
    }

    out.sort_by(|a, b| b.specific_range_nm_per_kg.total_cmp(&a.specific_range_nm_per_kg));
    out
}

/// Evaluates cross-track deviation (XTK) from a great-circle leg against RNP threshold (e.g., 0.3 or 1.0 NM).
pub fn evaluate_rnp_containment(
    leg_start: GeoPoint,
    leg_end: GeoPoint,
    aircraft_pos: GeoPoint,
    rnp_limit_nm: f64,
) -> RnpContainmentStatus {
    let crs_ab = leg_start.bearing_deg(leg_end).to_radians();
    let crs_ac = leg_start.bearing_deg(aircraft_pos).to_radians();
    let dist_ac_nm = leg_start.distance_m(aircraft_pos) * M_TO_NM;
    let xtk_nm = (dist_ac_nm * (crs_ac - crs_ab).sin()).abs();
    let limit = rnp_limit_nm.max(0.05);
    let ratio = xtk_nm / limit;

    RnpContainmentStatus {
        cross_track_error_nm: xtk_nm,
        rnp_limit_nm: limit,
        containment_ratio: ratio,
        rnp_alert: xtk_nm > limit,
    }
}
