//! TRACON Terminal Radar Vectoring Sequencer and Traffic Separation Monitor.
//! Computes downwind, base, 30-degree final ILS intercept headings, and speed/altitude step-downs.

use serde::{Deserialize, Serialize};
use wd_math::{DVec3, DEG_TO_RAD, M_TO_FT, M_TO_NM};
use wd_scenery::{AirportSpec, RunwayEnd};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadarVectorLeg {
    InitialArrival,
    Downwind,
    BaseTurn,
    InterceptFinal30Deg,
    ClearedApproach,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TraconVectorCommand {
    pub assigned_leg: RadarVectorLeg,
    pub assigned_heading_deg: f64,
    pub assigned_altitude_ft: f64,
    pub assigned_speed_kt: f64,
    pub distance_to_threshold_nm: f64,
    pub clearance_phraseology: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SeparationMonitorResult {
    pub pair_count: usize,
    pub loss_of_separation: bool,
    pub min_horizontal_nm: f64,
    pub min_vertical_ft: f64,
}

/// Computes TRACON approach vectors onto a runway end (`end_a` or `end_b`), assigning downwind,
/// base, 30-degree final intercept heading, and field-relative altitude step-downs.
pub fn compute_tracon_approach_vector(
    callsign: &str,
    airport: &AirportSpec,
    runway_end: &RunwayEnd,
    ac_pos_ned_m: DVec3,
    left_traffic: bool,
) -> TraconVectorCommand {
    let field_elev_ft = airport.elevation_m * M_TO_FT;
    let rwy_hdg = runway_end.heading_true_deg;
    let rwy_rad = rwy_hdg * DEG_TO_RAD;
    let dir_n = rwy_rad.cos();
    let dir_e = rwy_rad.sin();

    // Project aircraft onto runway approach coordinates (`along > 0` ahead of threshold into field)
    let dn = ac_pos_ned_m.x - runway_end.threshold_north_m;
    let de = ac_pos_ned_m.y - runway_end.threshold_east_m;
    let along_m = dn * dir_n + de * dir_e;
    let cross_m = -dn * dir_e + de * dir_n; // positive = right of final course
    let dist_nm = dn.hypot(de) * M_TO_NM;

    let traffic_sign = if left_traffic { -1.0 } else { 1.0 };
    let pattern_alt_ft = ((field_elev_ft + 2000.0) / 100.0).round() * 100.0;
    let glide_alt_ft = ((field_elev_ft + (dist_nm * 318.0).max(1200.0)) / 100.0).round() * 100.0;

    let (leg, hdg, alt_ft, spd_kt) = if along_m < -6500.0 && cross_m.abs() < 1600.0 {
        (
            RadarVectorLeg::ClearedApproach,
            rwy_hdg,
            glide_alt_ft.min(pattern_alt_ft),
            120.0,
        )
    } else if along_m < -5500.0 && cross_m.abs() < 4800.0 {
        let side = if cross_m >= 0.0 { -1.0 } else { 1.0 };
        let intercept = (rwy_hdg + side * 30.0).rem_euclid(360.0);
        (
            RadarVectorLeg::InterceptFinal30Deg,
            intercept,
            pattern_alt_ft,
            140.0,
        )
    } else if along_m < -4500.0 {
        // Turn perpendicular base inward toward extended centerline
        let base_dir = if cross_m >= 0.0 { -90.0 } else { 90.0 };
        (
            RadarVectorLeg::BaseTurn,
            (rwy_hdg + base_dir).rem_euclid(360.0),
            pattern_alt_ft + 500.0,
            160.0,
        )
    } else if cross_m * traffic_sign > 1200.0 {
        (
            RadarVectorLeg::Downwind,
            (rwy_hdg + 180.0).rem_euclid(360.0),
            pattern_alt_ft + 800.0,
            175.0,
        )
    } else {
        // Vector out onto downwind abeam field
        let abeam_hdg = (rwy_hdg + traffic_sign * 90.0 + 180.0).rem_euclid(360.0);
        (
            RadarVectorLeg::InitialArrival,
            abeam_hdg,
            pattern_alt_ft + 1000.0,
            190.0,
        )
    };

    let phrase = match leg {
        RadarVectorLeg::ClearedApproach => format!(
            "{}, {:.1} miles from threshold, cleared straight-in runway {}, maintain {} knots or less.",
            callsign, dist_nm, runway_end.designator, spd_kt as u32
        ),
        RadarVectorLeg::InterceptFinal30Deg => format!(
            "{}, fly heading {:03.0} to intercept final approach course, maintain {:.0}, cleared approach at intercept.",
            callsign, hdg, alt_ft
        ),
        RadarVectorLeg::BaseTurn => format!(
            "{}, turn base heading {:03.0}, descend and maintain {:.0}, reduce speed to {:.0} knots.",
            callsign, hdg, alt_ft, spd_kt
        ),
        RadarVectorLeg::Downwind => format!(
            "{}, fly heading {:03.0} downwind runway {}, descend and maintain {:.0}.",
            callsign, hdg, runway_end.designator, alt_ft
        ),
        RadarVectorLeg::InitialArrival => format!(
            "{}, expect vectors runway {} at {}, fly heading {:03.0}, descend to {:.0}.",
            callsign, runway_end.designator, airport.icao, hdg, alt_ft
        ),
    };

    TraconVectorCommand {
        assigned_leg: leg,
        assigned_heading_deg: hdg,
        assigned_altitude_ft: alt_ft,
        assigned_speed_kt: spd_kt,
        distance_to_threshold_nm: dist_nm,
        clearance_phraseology: phrase,
    }
}

/// Checks pairwise terminal radar separation (3.0 NM horizontal OR 1,000 ft vertical).
pub fn evaluate_terminal_separation(positions_ned: &[DVec3]) -> SeparationMonitorResult {
    let mut min_h_nm = f64::INFINITY;
    let mut min_v_ft = f64::INFINITY;
    let mut pairs = 0usize;
    let mut los = false;

    for i in 0..positions_ned.len() {
        for j in (i + 1)..positions_ned.len() {
            pairs += 1;
            let a = positions_ned[i];
            let b = positions_ned[j];
            let h_nm = (a.x - b.x).hypot(a.y - b.y) * M_TO_NM;
            let v_ft = ((a.z - b.z).abs()) * M_TO_FT;
            min_h_nm = min_h_nm.min(h_nm);
            min_v_ft = min_v_ft.min(v_ft);
            if h_nm < 3.0 && v_ft < 1000.0 {
                los = true;
            }
        }
    }

    if pairs == 0 {
        min_h_nm = 0.0;
        min_v_ft = 0.0;
    }

    SeparationMonitorResult {
        pair_count: pairs,
        loss_of_separation: los,
        min_horizontal_nm: min_h_nm,
        min_vertical_ft: min_v_ft,
    }
}
