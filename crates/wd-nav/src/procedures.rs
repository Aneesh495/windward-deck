//! Approach, departure, and visual traffic pattern procedures across all 6 regions.

use serde::{Deserialize, Serialize};
use wd_math::{GeoPoint, LocalTangentFrame, DEG_TO_RAD};
use wd_scenery::get_airport_by_icao;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProcedureType {
    VisualPattern,
    IlsApproach,
    MountainValleyApproach,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProcedureLeg {
    pub fix_name: String,
    pub position: GeoPoint,
    pub min_alt_ft: f64,
    pub target_speed_kt: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ApproachProcedure {
    pub id: String,
    pub airport_icao: String,
    pub runway_designator: String,
    pub kind: ProcedureType,
    pub legs: Vec<ProcedureLeg>,
}

pub fn procedures_for_airport(icao: &str) -> Vec<ApproachProcedure> {
    let Ok(ap) = get_airport_by_icao(icao) else {
        return Vec::new();
    };
    let rwy = ap.primary_runway();
    let frame: LocalTangentFrame = ap.tangent_frame();
    let hdg = rwy.end_a.heading_true_deg * DEG_TO_RAD;
    let dn = hdg.cos();
    let de = hdg.sin();
    let rn = -de;
    let re = dn;

    let elev_ft = ap.elevation_m * wd_math::M_TO_FT;
    let to_geo = |n: f64, e: f64, alt_agl_m: f64| -> GeoPoint {
        frame.ned_to_geo(wd_math::DVec3::new(n, e, -(ap.elevation_m + alt_agl_m)))
    };

    let iaf_n = rwy.end_a.threshold_north_m - dn * 9000.0;
    let iaf_e = rwy.end_a.threshold_east_m - de * 9000.0;
    let faf_n = rwy.end_a.threshold_north_m - dn * 4500.0;
    let faf_e = rwy.end_a.threshold_east_m - de * 4500.0;

    let ils_proc = ApproachProcedure {
        id: format!("{}_ILS_{}", ap.icao, rwy.end_a.designator),
        airport_icao: ap.icao.clone(),
        runway_designator: rwy.end_a.designator.clone(),
        kind: if ap.icao == "KASE" || ap.icao == "PAJN" {
            ProcedureType::MountainValleyApproach
        } else {
            ProcedureType::IlsApproach
        },
        legs: vec![
            ProcedureLeg {
                fix_name: format!("{}IAF", ap.icao),
                position: to_geo(iaf_n, iaf_e, 520.0),
                min_alt_ft: elev_ft + 1700.0,
                target_speed_kt: 135.0,
            },
            ProcedureLeg {
                fix_name: format!("{}FAF", ap.icao),
                position: to_geo(faf_n, faf_e, 240.0),
                min_alt_ft: elev_ft + 780.0,
                target_speed_kt: 110.0,
            },
            ProcedureLeg {
                fix_name: format!("RW{}", rwy.end_a.designator),
                position: to_geo(rwy.end_a.threshold_north_m, rwy.end_a.threshold_east_m, 15.0),
                min_alt_ft: elev_ft + 50.0,
                target_speed_kt: 70.0,
            },
        ],
    };

    let dw_n = rwy.end_a.threshold_north_m + rn * 1100.0;
    let dw_e = rwy.end_a.threshold_east_m + re * 1100.0;
    let base_n = rwy.end_a.threshold_north_m - dn * 1400.0 + rn * 1100.0;
    let base_e = rwy.end_a.threshold_east_m - de * 1400.0 + re * 1100.0;
    let fin_n = rwy.end_a.threshold_north_m - dn * 1400.0;
    let fin_e = rwy.end_a.threshold_east_m - de * 1400.0;

    let vfr_proc = ApproachProcedure {
        id: format!("{}_VFR_{}", ap.icao, rwy.end_a.designator),
        airport_icao: ap.icao.clone(),
        runway_designator: rwy.end_a.designator.clone(),
        kind: ProcedureType::VisualPattern,
        legs: vec![
            ProcedureLeg {
                fix_name: "DOWNWIND".into(),
                position: to_geo(dw_n, dw_e, 305.0),
                min_alt_ft: elev_ft + 1000.0,
                target_speed_kt: 85.0,
            },
            ProcedureLeg {
                fix_name: "BASE".into(),
                position: to_geo(base_n, base_e, 195.0),
                min_alt_ft: elev_ft + 640.0,
                target_speed_kt: 75.0,
            },
            ProcedureLeg {
                fix_name: "FINAL".into(),
                position: to_geo(fin_n, fin_e, 95.0),
                min_alt_ft: elev_ft + 310.0,
                target_speed_kt: 65.0,
            },
        ],
    };

    vec![ils_proc, vfr_proc]
}
