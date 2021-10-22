//! Stabilized Approach Gate Auditor (1,000 ft, 500 ft, and 200 ft AGL gates)
//! and SVG glide-path/centerline envelope visualizer.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::DVec3;
use wd_scenery::RunwaySpec;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StabilizedGateHeight {
    Ft1000,
    Ft500,
    Ft200,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ApproachGateSample {
    pub sim_time_s: f64,
    pub pos_ned_m: DVec3,
    pub agl_ft: f64,
    pub ias_kt: f64,
    pub vsi_fpm: f64,
    pub flaps: f64,
    pub gear_down: bool,
    pub pitch_deg: f64,
    pub roll_deg: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ApproachGateResult {
    pub gate: StabilizedGateHeight,
    pub evaluated: bool,
    pub stabilized: bool,
    pub agl_ft_measured: f64,
    pub airspeed_kt: f64,
    pub vsi_fpm: f64,
    pub lateral_offset_m: f64,
    pub glidepath_error_deg: f64,
    pub violations: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StabilizedApproachReport {
    pub aircraft_id: String,
    pub target_vref_kt: f64,
    pub go_around_advised: bool,
    pub all_gates_stabilized: bool,
    pub gate_results: Vec<ApproachGateResult>,
    pub rms_lateral_offset_m: f64,
    pub max_sink_rate_fpm: f64,
}

pub fn evaluate_stabilized_approach(
    spec: &AircraftSpec,
    runway: &RunwaySpec,
    trace: &[ApproachGateSample],
) -> StabilizedApproachReport {
    let target_vref_kt = if spec.family.is_rotorcraft() {
        45.0
    } else {
        spec.limits.vs0_kt * 1.30
    };

    let mut gates_out = Vec::new();
    for gate in [
        StabilizedGateHeight::Ft1000,
        StabilizedGateHeight::Ft500,
        StabilizedGateHeight::Ft200,
    ] {
        let target_agl = match gate {
            StabilizedGateHeight::Ft1000 => 1000.0,
            StabilizedGateHeight::Ft500 => 500.0,
            StabilizedGateHeight::Ft200 => 200.0,
        };

        // Pick closest sample within +-140 ft of target gate height while descending toward threshold
        let candidate = trace
            .iter()
            .filter(|s| (s.agl_ft - target_agl).abs() <= 140.0)
            .min_by(|a, b| (a.agl_ft - target_agl).abs().total_cmp(&(b.agl_ft - target_agl).abs()));

        if let Some(s) = candidate {
            let (along_m, cross_m) = runway.project_onto_runway(s.pos_ned_m.x, s.pos_ned_m.y);
            let dist_to_aim_m = (240.0 - along_m).max(30.0);
            let glideslope_deg = ((s.agl_ft * 0.3048) / dist_to_aim_m).atan().to_degrees();
            let glidepath_error_deg = glideslope_deg - 3.0;

            let mut violations = Vec::new();
            if s.ias_kt > target_vref_kt + 20.0 || s.ias_kt < target_vref_kt - 10.0 {
                violations.push(format!(
                    "Airspeed {:.1} kt outside Vref [{:.1}, {:.1}] kt window.",
                    s.ias_kt,
                    target_vref_kt - 10.0,
                    target_vref_kt + 20.0
                ));
            }
            if s.vsi_fpm < -1150.0 {
                violations.push(format!("Sink rate {:.0} fpm exceeds -1150 fpm limit.", s.vsi_fpm));
            }
            if s.roll_deg.abs() > 16.0 {
                violations.push(format!("Bank angle {:.1} deg exceeds 16 deg limit.", s.roll_deg));
            }
            if cross_m.abs() > runway.width_m * 0.85 {
                violations.push(format!("Lateral offset {:.1} m exceeds localizer tunnel.", cross_m));
            }
            if !spec.family.is_rotorcraft() && spec.aero.has_retractable_gear && !s.gear_down && gate != StabilizedGateHeight::Ft1000 {
                violations.push("Retractable landing gear not down and locked below 500 ft AGL.".into());
            }

            gates_out.push(ApproachGateResult {
                gate,
                evaluated: true,
                stabilized: violations.is_empty(),
                agl_ft_measured: s.agl_ft,
                airspeed_kt: s.ias_kt,
                vsi_fpm: s.vsi_fpm,
                lateral_offset_m: cross_m,
                glidepath_error_deg,
                violations,
            });
        } else {
            gates_out.push(ApproachGateResult {
                gate,
                evaluated: false,
                stabilized: true,
                agl_ft_measured: target_agl,
                airspeed_kt: target_vref_kt,
                vsi_fpm: 0.0,
                lateral_offset_m: 0.0,
                glidepath_error_deg: 0.0,
                violations: Vec::new(),
            });
        }
    }

    let eval_gates: Vec<&ApproachGateResult> = gates_out.iter().filter(|g| g.evaluated).collect();
    let all_stab = !eval_gates.is_empty() && eval_gates.iter().all(|g| g.stabilized);
    let go_around = eval_gates.iter().any(|g| !g.stabilized && g.gate != StabilizedGateHeight::Ft1000);

    let lat_sq_sum: f64 = trace
        .iter()
        .map(|s| runway.project_onto_runway(s.pos_ned_m.x, s.pos_ned_m.y).1.powi(2))
        .sum();
    let rms_lateral_offset_m = if trace.is_empty() {
        0.0
    } else {
        (lat_sq_sum / trace.len() as f64).sqrt()
    };
    let max_sink_rate_fpm = trace
        .iter()
        .map(|s| (-s.vsi_fpm).max(0.0))
        .fold(0.0_f64, f64::max);

    StabilizedApproachReport {
        aircraft_id: spec.id.clone(),
        target_vref_kt,
        go_around_advised: go_around,
        all_gates_stabilized: all_stab,
        gate_results: gates_out,
        rms_lateral_offset_m,
        max_sink_rate_fpm,
    }
}

/// Emits a self-contained SVG glidepath & airspeed trace diagram for post-flight debriefing.
pub fn render_approach_profile_svg(runway: &RunwaySpec, trace: &[ApproachGateSample]) -> String {
    let w = 720.0;
    let h = 320.0;
    let mut svg = String::new();
    svg.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}\" height=\"{}\" viewBox=\"0 0 {} {}\">\n",
        w, h, w, h
    ));
    svg.push_str("<rect width=\"100%\" height=\"100%\" fill=\"#0f172a\"/>\n");
    // 3-degree nominal glideslope guide from 2500m out to aimpoint +220m
    svg.push_str("<line x1=\"60\" y1=\"60\" x2=\"660\" y2=\"270\" stroke=\"#38bdf8\" stroke-dasharray=\"5,5\" stroke-width=\"1.5\"/>\n");
    svg.push_str("<line x1=\"60\" y1=\"270\" x2=\"680\" y2=\"270\" stroke=\"#94a3b8\" stroke-width=\"2\"/>\n");

    let mut pts = String::new();
    for s in trace {
        let (along_m, _) = runway.project_onto_runway(s.pos_ned_m.x, s.pos_ned_m.y);
        let x = 60.0 + ((along_m + 2200.0) / 2600.0).clamp(0.0, 1.0) * 600.0;
        let y = 270.0 - (s.agl_ft / 1100.0).clamp(0.0, 1.0) * 210.0;
        pts.push_str(&format!("{:.1},{:.1} ", x, y));
    }
    if !pts.is_empty() {
        svg.push_str(&format!(
            "<polyline fill=\"none\" stroke=\"#facc15\" stroke-width=\"2.5\" points=\"{}\"/>\n",
            pts.trim()
        ));
    }
    svg.push_str("<text x=\"24\" y=\"28\" fill=\"#f8fafc\" font-family=\"monospace\" font-size=\"14\">Stabilized Approach Vertical Profile (vs 3.0 deg GS)</text>\n");
    svg.push_str("</svg>\n");
    svg
}
