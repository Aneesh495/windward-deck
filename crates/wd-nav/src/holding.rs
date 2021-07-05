//! FAA AIM 5-3-8 Holding Pattern entry classifier, DME arc tracking, and VNAV descent guidance.

use serde::{Deserialize, Serialize};
use wd_math::{wrap_360, wrap_pi, GeoPoint, LocalTangentFrame, DEG_TO_RAD, M_TO_NM, RAD_TO_DEG};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoldTurnDirection {
    RightStandard,
    LeftNonStandard,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoldEntryProcedure {
    Direct,
    Teardrop,
    Parallel,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HoldingPatternSpec {
    pub fix_ident: String,
    pub fix_position: GeoPoint,
    pub inbound_course_deg: f64,
    pub leg_time_min: f64,
    pub turn_direction: HoldTurnDirection,
    pub altitude_ft: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HoldingGuidance {
    pub entry: HoldEntryProcedure,
    pub outbound_course_deg: f64,
    pub wind_corrected_outbound_time_s: f64,
    pub racetrack_waypoints: Vec<GeoPoint>,
}

impl HoldingPatternSpec {
    /// Classifies FAA AIM 5-3-8 holding entry based on aircraft inbound heading toward the fix.
    pub fn classify_entry(&self, aircraft_heading_to_fix_deg: f64) -> HoldEntryProcedure {
        let outbound = wrap_360(self.inbound_course_deg + 180.0);
        // Angle of aircraft inbound track relative to outbound course (signed -180..+180, positive right)
        let rel_deg =
            wrap_pi((aircraft_heading_to_fix_deg - outbound) * DEG_TO_RAD) * RAD_TO_DEG;

        match self.turn_direction {
            HoldTurnDirection::RightStandard => {
                // Parallel: outbound -70..0..+0? Wait: standard right turns -> Teardrop is 70 deg on holding side (left of outbound-180? let's be exact):
                // Aircraft heading TOWARD fix. Outbound heading points AWAY from fix into the hold.
                // Sector (a) Parallel: inbound track within 110 deg on NON-HOLDING side of outbound (left of outbound for right-turn hold): -110 <= rel <= 0
                // Sector (b) Teardrop: inbound track within 70 deg on HOLDING side (right of outbound): 0 < rel <= +70
                // Sector (c) Direct: remaining 180 deg sector
                if (-110.0..=0.0).contains(&rel_deg) {
                    HoldEntryProcedure::Parallel
                } else if (0.0..=70.0).contains(&rel_deg) {
                    HoldEntryProcedure::Teardrop
                } else {
                    HoldEntryProcedure::Direct
                }
            }
            HoldTurnDirection::LeftNonStandard => {
                // Mirrored for left turns:
                // Parallel on right (non-holding side): 0 <= rel <= +110
                // Teardrop on left (holding side): -70 <= rel < 0
                if (0.0..=110.0).contains(&rel_deg) {
                    HoldEntryProcedure::Parallel
                } else if (-70.0..0.0).contains(&rel_deg) {
                    HoldEntryProcedure::Teardrop
                } else {
                    HoldEntryProcedure::Direct
                }
            }
        }
    }

    /// Generates racetrack waypoints and headwind/tailwind adjusted outbound leg duration.
    pub fn build_guidance(
        &self,
        aircraft_heading_to_fix_deg: f64,
        tas_kt: f64,
        wind_from_deg: f64,
        wind_speed_kt: f64,
    ) -> HoldingGuidance {
        let entry = self.classify_entry(aircraft_heading_to_fix_deg);
        let outbound = wrap_360(self.inbound_course_deg + 180.0);

        // Adjust outbound timing so inbound leg meets target time_min (~1.0 min below 14,000 ft)
        let in_rad = self.inbound_course_deg.to_radians();
        let wind_to_rad = (wind_from_deg + 180.0).to_radians();
        let tailwind_on_inbound_kt =
            wind_speed_kt * (wind_to_rad.cos() * in_rad.cos() + wind_to_rad.sin() * in_rad.sin());
        let inbound_gs = (tas_kt + tailwind_on_inbound_kt).max(40.0);
        let outbound_gs = (tas_kt - tailwind_on_inbound_kt).max(40.0);
        let base_s = self.leg_time_min.clamp(0.5, 3.0) * 60.0;
        let outbound_time_s = (base_s * (inbound_gs / outbound_gs)).clamp(25.0, 180.0);

        // Build 4 racetrack geo waypoints anchored at fix
        let frame = LocalTangentFrame::new(self.fix_position);
        let tas_mps = tas_kt.max(50.0) * 0.514444;
        // Standard rate 3 deg/s => turn radius R = v / omega
        let omega = 3.0_f64.to_radians();
        let turn_r_m = tas_mps / omega;
        let side_sign = match self.turn_direction {
            HoldTurnDirection::RightStandard => 1.0,
            HoldTurnDirection::LeftNonStandard => -1.0,
        };
        let in_n = in_rad.cos();
        let in_e = in_rad.sin();
        // Vector pointing into the holding side perpendicular to inbound course
        let lat_n = -side_sign * in_e;
        let lat_e = side_sign * in_n;
        let leg_len_m = tas_mps * base_s;

        let p_outbound_start = frame.ned_to_geo(wd_math::DVec3::new(
            lat_n * (2.0 * turn_r_m),
            lat_e * (2.0 * turn_r_m),
            -(self.altitude_ft * 0.3048),
        ));
        let p_outbound_end = frame.ned_to_geo(wd_math::DVec3::new(
            lat_n * (2.0 * turn_r_m) - in_n * leg_len_m,
            lat_e * (2.0 * turn_r_m) - in_e * leg_len_m,
            -(self.altitude_ft * 0.3048),
        ));
        let p_inbound_start = frame.ned_to_geo(wd_math::DVec3::new(
            -in_n * leg_len_m,
            -in_e * leg_len_m,
            -(self.altitude_ft * 0.3048),
        ));

        HoldingGuidance {
            entry,
            outbound_course_deg: outbound,
            wind_corrected_outbound_time_s: outbound_time_s,
            racetrack_waypoints: vec![
                self.fix_position,
                p_outbound_start,
                p_outbound_end,
                p_inbound_start,
                self.fix_position,
            ],
        }
    }
}

/// Computes tangential heading steer to fly a constant `arc_radius_nm` DME arc around `station`.
pub fn compute_dme_arc_steer_deg(
    station: GeoPoint,
    aircraft: GeoPoint,
    arc_radius_nm: f64,
    clockwise: bool,
) -> (f64, f64) {
    let frame = LocalTangentFrame::new(station);
    let ned = frame.geo_to_ned(aircraft);
    let dist_m = ned.x.hypot(ned.y).max(1.0);
    let dme_nm = dist_m * M_TO_NM;
    let radial_deg = wrap_360(ned.y.atan2(ned.x).to_degrees());

    let tangent_deg = if clockwise {
        wrap_360(radial_deg + 90.0)
    } else {
        wrap_360(radial_deg - 90.0)
    };
    let radial_err_nm = dme_nm - arc_radius_nm;
    // Intercept correction up to +-35 deg inward/outward
    let sign = if clockwise { 1.0 } else { -1.0 };
    let intercept_corr = (radial_err_nm * 28.0).clamp(-35.0, 35.0) * sign;
    (wrap_360(tangent_deg + intercept_corr), radial_err_nm)
}

/// Computes required VNAV vertical speed (ft/min, negative down) for a target descent gradient.
pub fn compute_vnav_required_vsi_fpm(ground_speed_kt: f64, flight_path_angle_deg: f64) -> f64 {
    let gs_ft_per_min = ground_speed_kt * 101.26859;
    -gs_ft_per_min * flight_path_angle_deg.to_radians().tan()
}
