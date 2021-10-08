//! Aerodynamic polar extractor (CL/CD/L_D vs AoA) and excess-power climb curve solver.

use serde::{Deserialize, Serialize};
use wd_aircraft::{AircraftSpec, EngineKind};
use wd_math::{AtmosphereSample, AtmosphereState, GRAVITY_MPS2, KT_TO_MPS};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AeroPolarPoint {
    pub alpha_deg: f64,
    pub flap_norm: f64,
    pub cl: f64,
    pub cd_total: f64,
    pub cm: f64,
    pub lift_to_drag: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExcessPowerPoint {
    pub eas_kt: f64,
    pub tas_kt: f64,
    pub drag_n: f64,
    pub thrust_avail_n: f64,
    pub power_req_kw: f64,
    pub power_avail_kw: f64,
    pub rate_of_climb_fpm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FixedWingPolarReport {
    pub aircraft_id: String,
    pub clean_polar: Vec<AeroPolarPoint>,
    pub full_flap_polar: Vec<AeroPolarPoint>,
    pub max_ld_clean: f64,
    pub best_ld_alpha_deg: f64,
    pub climb_curve_sea_level: Vec<ExcessPowerPoint>,
    pub peak_roc_fpm: f64,
    pub best_vy_kt: f64,
}

pub fn extract_fixed_wing_polar(spec: &AircraftSpec, mass_kg: f64) -> FixedWingPolarReport {
    let mut clean_polar = Vec::new();
    let mut full_flap_polar = Vec::new();
    let ar = (spec.aero.wing_span_m.powi(2)) / spec.aero.wing_area_m2.max(1.0);
    let _ar = ar;

    let sample_curve = |flap: f64| -> Vec<AeroPolarPoint> {
        let mut pts = Vec::new();
        for a_i in -6..=20 {
            let alpha = a_i as f64;
            let cl = spec.aero.cl_alpha_flap.eval(alpha, flap);
            let cd_prof = spec.aero.cd_alpha_flap.eval(alpha, flap);
            let cd_ind = spec.aero.induced_drag_k * cl * cl;
            let cd_tot = (cd_prof + cd_ind).max(0.004);
            let cm = spec.aero.cm_alpha.eval(alpha);
            pts.push(AeroPolarPoint {
                alpha_deg: alpha,
                flap_norm: flap,
                cl,
                cd_total: cd_tot,
                cm,
                lift_to_drag: cl / cd_tot,
            });
        }
        pts
    };

    clean_polar.extend(sample_curve(0.0));
    full_flap_polar.extend(sample_curve(1.0));

    let mut max_ld = 0.0_f64;
    let mut best_alpha = 4.0_f64;
    for p in &clean_polar {
        if p.lift_to_drag > max_ld && p.alpha_deg <= spec.aero.stall_alpha_deg {
            max_ld = p.lift_to_drag;
            best_alpha = p.alpha_deg;
        }
    }

    let atm = AtmosphereState::default().sample(0.0);
    let climb_curve_sea_level = evaluate_excess_power_curve(spec, mass_kg, &atm);
    let mut peak_roc = -5000.0_f64;
    let mut best_vy = spec.limits.vy_kt;
    for pt in &climb_curve_sea_level {
        if pt.rate_of_climb_fpm > peak_roc {
            peak_roc = pt.rate_of_climb_fpm;
            best_vy = pt.eas_kt;
        }
    }

    FixedWingPolarReport {
        aircraft_id: spec.id.clone(),
        clean_polar,
        full_flap_polar,
        max_ld_clean: max_ld,
        best_ld_alpha_deg: best_alpha,
        climb_curve_sea_level,
        peak_roc_fpm: peak_roc,
        best_vy_kt: best_vy,
    }
}

pub fn evaluate_excess_power_curve(
    spec: &AircraftSpec,
    mass_kg: f64,
    atm: &AtmosphereSample,
) -> Vec<ExcessPowerPoint> {
    let mut pts = Vec::new();
    let weight_n = mass_kg * GRAVITY_MPS2;
    let min_kt = (spec.limits.vs1_kt * 1.05).max(38.0).floor() as i32;
    let max_kt = (spec.limits.vno_kt * 1.05).max(min_kt as f64 + 40.0).ceil() as i32;
    let step = ((max_kt - min_kt) / 14).max(4);

    let mut spd = min_kt;
    while spd <= max_kt {
        let eas_kt = spd as f64;
        let tas_mps = atm.eas_to_tas(eas_kt * KT_TO_MPS);
        let q = 0.5 * atm.density_kgm3 * tas_mps * tas_mps;
        let cl_req = (weight_n / (q * spec.aero.wing_area_m2).max(1.0)).clamp(-0.5, 2.2);
        // Find approximate clean alpha matching cl_req via linear lookup
        let cd0 = spec.aero.cd_alpha_flap.eval(2.0, 0.0);
        let cd = cd0 + spec.aero.induced_drag_k * cl_req * cl_req;
        let drag_n = q * spec.aero.wing_area_m2 * cd;
        let p_req_w = drag_n * tas_mps;

        let sigma = atm.sigma;
        let p_avail_w = match spec.propulsion.kind {
            EngineKind::PistonProp | EngineKind::PistonRotor => {
                spec.propulsion.max_power_watts
                    * sigma.powf(spec.propulsion.altitude_lapse_exp.max(0.7))
                    * spec.propulsion.prop_efficiency_nominal
            }
            EngineKind::Turboprop | EngineKind::TurboshaftRotor => {
                spec.propulsion.max_power_watts
                    * sigma.powf(spec.propulsion.altitude_lapse_exp.max(0.55))
                    * spec.propulsion.prop_efficiency_nominal
            }
            EngineKind::Turbofan => {
                spec.propulsion.max_static_thrust_n * sigma.powf(0.75) * tas_mps
            }
            EngineKind::UnpoweredGlider => 0.0,
        };
        let thrust_n = if tas_mps > 1.0 { p_avail_w / tas_mps } else { 0.0 };
        let roc_mps = (p_avail_w - p_req_w) / weight_n;

        pts.push(ExcessPowerPoint {
            eas_kt,
            tas_kt: tas_mps / KT_TO_MPS,
            drag_n,
            thrust_avail_n: thrust_n,
            power_req_kw: p_req_w / 1000.0,
            power_avail_kw: p_avail_w / 1000.0,
            rate_of_climb_fpm: roc_mps * 196.8504,
        });
        spd += step;
    }
    pts
}

/// Emits an SVG vector polar plot (`CL/CD` & Excess Power ROC) for documentation or artifacts.
pub fn render_polar_svg(rep: &FixedWingPolarReport) -> String {
    let mut svg = String::from(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"640\" height=\"320\" viewBox=\"0 0 640 320\">\n\
         <rect width=\"640\" height=\"320\" fill=\"#0f172a\"/>\n\
         <text x=\"20\" y=\"28\" fill=\"#e2e8f0\" font-family=\"monospace\" font-size=\"14\">Polar &amp; Climb Sweep</text>\n",
    );
    let mut poly_pts = Vec::new();
    for p in &rep.clean_polar {
        let x = 60.0 + ((p.alpha_deg + 6.0) / 26.0) * 520.0;
        let y = 270.0 - (p.cl.clamp(-0.5, 2.0) + 0.5) / 2.5 * 200.0;
        poly_pts.push(format!("{:.1},{:.1}", x, y));
    }
    svg.push_str(&format!(
        "<polyline fill=\"none\" stroke=\"#38bdf8\" stroke-width=\"2.5\" points=\"{}\"/>\n",
        poly_pts.join(" ")
    ));
    svg.push_str("</svg>\n");
    svg
}
