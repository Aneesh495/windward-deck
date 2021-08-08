//! TCAS II Closest-Point-of-Approach (CPA) solver generating Traffic (TA) and Resolution (RA) advisories.

use crate::traffic::TrafficAircraft;
use serde::{Deserialize, Serialize};
use wd_math::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TcasLevel {
    Clear,
    Proximate,
    TrafficAdvisoryTa,
    ResolutionClimbRa,
    ResolutionDescendRa,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TcasAdvisory {
    pub level: TcasLevel,
    pub target_callsign: Option<String>,
    pub slant_range_nm: f64,
    pub relative_alt_ft: f64,
    pub tau_seconds: Option<f64>,
    pub callout_text: String,
}

pub fn evaluate_tcas(
    own_pos_ned: DVec3,
    own_vel_ned: DVec3,
    traffic: &[TrafficAircraft],
) -> TcasAdvisory {
    let mut worst = TcasAdvisory {
        level: TcasLevel::Clear,
        target_callsign: None,
        slant_range_nm: 99.9,
        relative_alt_ft: 0.0,
        tau_seconds: None,
        callout_text: "CLEAR OF TRAFFIC".into(),
    };
    let mut best_priority = 0u8;

    for target in traffic {
        let rel_pos = target.pos_ned_m - own_pos_ned;
        let rel_vel = target.vel_ned_mps - own_vel_ned;
        let horiz_m = rel_pos.x.hypot(rel_pos.y);
        let alt_diff_m = (-target.pos_ned_m.z) - (-own_pos_ned.z);
        let alt_diff_ft = alt_diff_m * wd_math::M_TO_FT;
        let slant_nm = rel_pos.length() * wd_math::M_TO_NM;

        // Horizontal closure rate & CPA tau
        let rel_spd_sq = rel_vel.length_sq();
        let tau_s = if rel_spd_sq > 1.0 {
            let t_cpa = -rel_pos.dot(rel_vel) / rel_spd_sq;
            if t_cpa > 0.0 { Some(t_cpa) } else { None }
        } else {
            None
        };

        let cpa_dist_m = if let Some(t) = tau_s {
            (rel_pos + rel_vel * t.min(60.0)).length()
        } else {
            rel_pos.length()
        };

        let (lvl, prio, text) = if let Some(tau) = tau_s {
            if tau <= 25.0 && cpa_dist_m < 900.0 && alt_diff_ft.abs() < 600.0 {
                if alt_diff_ft >= 0.0 {
                    (TcasLevel::ResolutionDescendRa, 4, "DESCEND, DESCEND")
                } else {
                    (TcasLevel::ResolutionClimbRa, 4, "CLIMB, CLIMB")
                }
            } else if tau <= 42.0 && horiz_m < 5500.0 && alt_diff_ft.abs() < 1200.0 {
                (TcasLevel::TrafficAdvisoryTa, 3, "TRAFFIC, TRAFFIC")
            } else if slant_nm < 4.0 && alt_diff_ft.abs() < 1200.0 {
                (TcasLevel::Proximate, 2, "PROXIMATE TRAFFIC")
            } else {
                (TcasLevel::Clear, 1, "CLEAR")
            }
        } else if horiz_m < 1400.0 && alt_diff_ft.abs() < 500.0 {
            (TcasLevel::TrafficAdvisoryTa, 3, "TRAFFIC, TRAFFIC")
        } else if slant_nm < 3.5 && alt_diff_ft.abs() < 1200.0 {
            (TcasLevel::Proximate, 2, "PROXIMATE TRAFFIC")
        } else {
            (TcasLevel::Clear, 1, "CLEAR")
        };

        if prio > best_priority || (prio == best_priority && slant_nm < worst.slant_range_nm) {
            best_priority = prio;
            worst = TcasAdvisory {
                level: lvl,
                target_callsign: if prio >= 2 { Some(target.callsign.clone()) } else { None },
                slant_range_nm: slant_nm,
                relative_alt_ft: alt_diff_ft,
                tau_seconds: tau_s,
                callout_text: text.into(),
            };
        }
    }

    worst
}
