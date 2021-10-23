//! Forward-looking TAWS/EGPWS Terrain Clearance Radar, Vertical Situation Display (VSD)
//! corridor slicer, and weather reflectivity color sector bins for MFD navigation pages.

use serde::{Deserialize, Serialize};
use wd_math::{DVec3, DEG_TO_RAD, M_TO_FT};
use wd_scenery::SceneryWorld;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TawsBandColor {
    BlackClear,
    DarkGreenSafe,
    LowAmberCaution,
    HighYellowAlert,
    SolidRedPullUp,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VsdTerrainSliceSample {
    pub range_nm: f64,
    pub terrain_elev_ft: f64,
    pub aircraft_projected_alt_ft: f64,
    pub clearance_ft: f64,
    pub taws_band: TawsBandColor,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MfdTawsSweepReport {
    pub sweep_heading_deg: f64,
    pub max_range_nm: f64,
    pub pull_up_warning: bool,
    pub caution_terrain: bool,
    pub highest_peak_ft: f64,
    pub min_clearance_ft: f64,
    pub vsd_profile: Vec<VsdTerrainSliceSample>,
    /// Polar radar grid `[ring_idx][azimuth_bin]` (6 range rings x 13 azimuth rays across +-45 deg)
    pub sector_bands: Vec<Vec<TawsBandColor>>,
}

/// Evaluates forward EGPWS peaks mode & Vertical Situation Display along aircraft track and FPA.
pub fn scan_forward_taws_radar(
    world: &SceneryWorld,
    pos_ned_m: DVec3,
    track_deg: f64,
    fpa_deg: f64,
    max_range_nm: f64,
) -> MfdTawsSweepReport {
    let ac_alt_ft = (-pos_ned_m.z) * M_TO_FT;
    let range_nm = max_range_nm.clamp(5.0, 40.0);
    let range_m = range_nm * 1852.0;

    let mut highest_peak_ft = f64::NEG_INFINITY;
    let mut min_clearance_ft = f64::INFINITY;
    let mut pull_up_warning = false;
    let mut caution_terrain = false;

    // 1. Centerline Vertical Situation Display (16 slices forward)
    let mut vsd_profile = Vec::with_capacity(16);
    let trk_rad = track_deg * DEG_TO_RAD;
    let tan_fpa = (fpa_deg * DEG_TO_RAD).tan();

    for step in 1..=16 {
        let d_m = range_m * (step as f64 / 16.0);
        let d_nm = d_m / 1852.0;
        let qn = pos_ned_m.x + trk_rad.cos() * d_m;
        let qe = pos_ned_m.y + trk_rad.sin() * d_m;
        let terr_ft = world.elevation_at(qn, qe) * M_TO_FT;
        let proj_alt_ft = ac_alt_ft + (d_m * tan_fpa) * M_TO_FT;
        let clearance_ft = proj_alt_ft - terr_ft;
        let instant_diff_ft = terr_ft - ac_alt_ft;

        highest_peak_ft = highest_peak_ft.max(terr_ft);
        min_clearance_ft = min_clearance_ft.min(clearance_ft);

        let band = classify_taws_band(instant_diff_ft, clearance_ft, d_nm);
        if band == TawsBandColor::SolidRedPullUp && d_nm < 12.0 {
            pull_up_warning = true;
        } else if matches!(band, TawsBandColor::HighYellowAlert | TawsBandColor::SolidRedPullUp) && d_nm < 18.0 {
            caution_terrain = true;
        }

        vsd_profile.push(VsdTerrainSliceSample {
            range_nm: d_nm,
            terrain_elev_ft: terr_ft,
            aircraft_projected_alt_ft: proj_alt_ft,
            clearance_ft,
            taws_band: band,
        });
    }

    // 2. 6-ring x 13-azimuth MFD Plan-View TAWS arc (+-45 deg relative to track)
    let mut sector_bands = Vec::with_capacity(6);
    for ring in 1..=6 {
        let d_m = range_m * (ring as f64 / 6.0);
        let d_nm = d_m / 1852.0;
        let mut rays = Vec::with_capacity(13);
        for az_i in -6..=6 {
            let az_deg = track_deg + (az_i as f64 * 7.5);
            let az_rad = az_deg * DEG_TO_RAD;
            let qn = pos_ned_m.x + az_rad.cos() * d_m;
            let qe = pos_ned_m.y + az_rad.sin() * d_m;
            let terr_ft = world.elevation_at(qn, qe) * M_TO_FT;
            let instant_diff_ft = terr_ft - ac_alt_ft;
            let clr_ft = ac_alt_ft + (d_m * tan_fpa) * M_TO_FT - terr_ft;
            rays.push(classify_taws_band(instant_diff_ft, clr_ft, d_nm));
        }
        sector_bands.push(rays);
    }

    MfdTawsSweepReport {
        sweep_heading_deg: track_deg.rem_euclid(360.0),
        max_range_nm: range_nm,
        pull_up_warning,
        caution_terrain,
        highest_peak_ft,
        min_clearance_ft,
        vsd_profile,
        sector_bands,
    }
}

fn classify_taws_band(terr_minus_ac_ft: f64, projected_clearance_ft: f64, range_nm: f64) -> TawsBandColor {
    if (terr_minus_ac_ft > 1500.0 || projected_clearance_ft < 100.0) && range_nm < 10.0 {
        TawsBandColor::SolidRedPullUp
    } else if terr_minus_ac_ft > 500.0 || projected_clearance_ft < 350.0 {
        TawsBandColor::HighYellowAlert
    } else if terr_minus_ac_ft > -500.0 {
        TawsBandColor::LowAmberCaution
    } else if terr_minus_ac_ft > -2000.0 {
        TawsBandColor::DarkGreenSafe
    } else {
        TawsBandColor::BlackClear
    }
}
