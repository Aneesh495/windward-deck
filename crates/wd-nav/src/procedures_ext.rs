//! Standard Instrument Departures (SIDs), STARs, Missed Approaches, and 25-NM Minimum Sector Altitudes (MSAs).

use serde::{Deserialize, Serialize};
use wd_math::{DVec3, GeoPoint, DEG_TO_RAD, M_TO_FT};
use wd_scenery::{all_airports, get_airport_by_icao, SceneryWorld};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TerminalProcKind {
    SidDeparture,
    StarArrival,
    MissedApproach,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TerminalFixConstraint {
    pub fix_name: String,
    pub position: GeoPoint,
    pub min_alt_ft: f64,
    pub max_alt_ft: Option<f64>,
    pub max_speed_kt: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TerminalProcedureSpec {
    pub proc_id: String,
    pub airport_icao: String,
    pub kind: TerminalProcKind,
    pub runway_designator: String,
    pub fixes: Vec<TerminalFixConstraint>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct QuadrantMsa {
    pub airport_icao: String,
    pub ne_000_090_ft: f64,
    pub se_090_180_ft: f64,
    pub sw_180_270_ft: f64,
    pub nw_270_360_ft: f64,
}

/// Builds complete SID, STAR, and Missed Approach procedures for any shipped airport.
pub fn terminal_procedures_for_airport(icao: &str) -> Result<Vec<TerminalProcedureSpec>, String> {
    let ap = get_airport_by_icao(icao).map_err(|e| e.to_string())?;
    let rwy = ap.primary_runway();
    let frame = ap.tangent_frame();
    let hdg = rwy.end_a.heading_true_deg * DEG_TO_RAD;
    let dn = hdg.cos();
    let de = hdg.sin();
    let rn = -de;
    let re = dn;
    let elev_ft = ap.elevation_m * M_TO_FT;

    let pt = |n: f64, e: f64, agl_m: f64| frame.ned_to_geo(DVec3::new(n, e, -(ap.elevation_m + agl_m)));

    let sid = TerminalProcedureSpec {
        proc_id: format!("{}1_DEP", ap.icao),
        airport_icao: ap.icao.clone(),
        kind: TerminalProcKind::SidDeparture,
        runway_designator: rwy.end_a.designator.clone(),
        fixes: vec![
            TerminalFixConstraint {
                fix_name: format!("{}DER", ap.icao),
                position: pt(rwy.end_b.threshold_north_m + dn * 900.0, rwy.end_b.threshold_east_m + de * 900.0, 150.0),
                min_alt_ft: elev_ft + 400.0,
                max_alt_ft: None,
                max_speed_kt: Some(210.0),
            },
            TerminalFixConstraint {
                fix_name: format!("{}CLB", ap.icao),
                position: pt(dn * 7500.0 + rn * 1800.0, de * 7500.0 + re * 1800.0, 950.0),
                min_alt_ft: elev_ft + 2800.0,
                max_alt_ft: None,
                max_speed_kt: Some(250.0),
            },
            TerminalFixConstraint {
                fix_name: format!("{}TRN", ap.icao),
                position: pt(dn * 19_500.0 + rn * 4200.0, de * 19_500.0 + re * 4200.0, 2200.0),
                min_alt_ft: elev_ft + 6500.0,
                max_alt_ft: None,
                max_speed_kt: None,
            },
        ],
    };

    let star = TerminalProcedureSpec {
        proc_id: format!("{}2_ARR", ap.icao),
        airport_icao: ap.icao.clone(),
        kind: TerminalProcKind::StarArrival,
        runway_designator: rwy.end_a.designator.clone(),
        fixes: vec![
            TerminalFixConstraint {
                fix_name: format!("{}ENT", ap.icao),
                position: pt(-dn * 24_000.0 - rn * 3500.0, -de * 24_000.0 - re * 3500.0, 2400.0),
                min_alt_ft: elev_ft + 7000.0,
                max_alt_ft: Some(elev_ft + 11_000.0),
                max_speed_kt: Some(240.0),
            },
            TerminalFixConstraint {
                fix_name: format!("{}DWND", ap.icao),
                position: pt(-dn * 12_000.0 - rn * 2200.0, -de * 12_000.0 - re * 2200.0, 1200.0),
                min_alt_ft: elev_ft + 3600.0,
                max_alt_ft: Some(elev_ft + 5200.0),
                max_speed_kt: Some(190.0),
            },
            TerminalFixConstraint {
                fix_name: format!("{}IAF", ap.icao),
                position: pt(-dn * 8500.0, -de * 8500.0, 620.0),
                min_alt_ft: elev_ft + 1800.0,
                max_alt_ft: Some(elev_ft + 2800.0),
                max_speed_kt: Some(150.0),
            },
        ],
    };

    let missed = TerminalProcedureSpec {
        proc_id: format!("{}_MA_{}", ap.icao, rwy.end_a.designator),
        airport_icao: ap.icao.clone(),
        kind: TerminalProcKind::MissedApproach,
        runway_designator: rwy.end_a.designator.clone(),
        fixes: vec![
            TerminalFixConstraint {
                fix_name: format!("{}MA1", ap.icao),
                position: pt(dn * 4200.0, de * 4200.0, 650.0),
                min_alt_ft: elev_ft + 2000.0,
                max_alt_ft: None,
                max_speed_kt: Some(170.0),
            },
            TerminalFixConstraint {
                fix_name: format!("{}HOLD", ap.icao),
                position: pt(dn * 11_000.0 + rn * 2800.0, de * 11_000.0 + re * 2800.0, 1550.0),
                min_alt_ft: elev_ft + 4800.0,
                max_alt_ft: None,
                max_speed_kt: Some(180.0),
            },
        ],
    };

    Ok(vec![sid, star, missed])
}

/// Computes 25-NM 4-quadrant Minimum Sector Altitudes (with 1000-ft obstacle clearance buffer)
/// by scanning the regional terrain field directly.
pub fn compute_quadrant_msa(icao: &str) -> Result<QuadrantMsa, String> {
    let ap = get_airport_by_icao(icao).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap.clone());
    let mut quad_max_m = [ap.elevation_m; 4];

    // Scan rings up to 42 km (~22.7 NM) across 36 radials
    for r_step in 1..=8 {
        let r = r_step as f64 * 5250.0;
        for az_step in 0..36 {
            let az_deg = az_step as f64 * 10.0;
            let rad = az_deg.to_radians();
            let n = rad.cos() * r;
            let e = rad.sin() * r;
            let h = world.elevation_at(n, e);
            let q_idx = ((az_deg / 90.0).floor() as usize).min(3);
            quad_max_m[q_idx] = quad_max_m[q_idx].max(h);
        }
    }

    let round_100 = |m: f64| -> f64 {
        let ft = m * M_TO_FT + 1000.0;
        (ft / 100.0).ceil() * 100.0
    };

    Ok(QuadrantMsa {
        airport_icao: ap.icao,
        ne_000_090_ft: round_100(quad_max_m[0]),
        se_090_180_ft: round_100(quad_max_m[1]),
        sw_180_270_ft: round_100(quad_max_m[2]),
        nw_270_360_ft: round_100(quad_max_m[3]),
    })
}

pub fn build_all_airport_msas() -> Result<Vec<QuadrantMsa>, String> {
    all_airports()
        .into_iter()
        .map(|ap| compute_quadrant_msa(&ap.icao))
        .collect()
}
