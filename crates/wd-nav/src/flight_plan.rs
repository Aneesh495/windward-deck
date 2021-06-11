//! Enroute flight plans, wind-triangle groundspeed/ETE/fuel computation, XTK, and Top-of-Descent.

use crate::NavError;
use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::{wrap_360, wrap_pi, GeoPoint, WindField, M_TO_NM};
use wd_scenery::get_airport_by_icao;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavWaypoint {
    pub ident: String,
    pub position: GeoPoint,
    pub planned_alt_ft: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavLeg {
    pub from: NavWaypoint,
    pub to: NavWaypoint,
    pub distance_nm: f64,
    pub desired_track_true_deg: f64,
    pub wind_correction_deg: f64,
    pub heading_true_deg: f64,
    pub ground_speed_kt: f64,
    pub ete_min: f64,
    pub leg_fuel_kg: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LegProgress {
    pub active_leg_idx: usize,
    pub dtk_true_deg: f64,
    pub bearing_to_next_deg: f64,
    pub dist_to_next_nm: f64,
    pub cross_track_error_nm: f64,
    pub ete_next_min: f64,
    pub tod_distance_nm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightPlan {
    pub schema_version: u32,
    pub departure_icao: String,
    pub destination_icao: String,
    pub cruise_alt_ft: f64,
    pub cruise_tas_kt: f64,
    pub waypoints: Vec<NavWaypoint>,
    pub legs: Vec<NavLeg>,
    pub total_distance_nm: f64,
    pub total_ete_min: f64,
    pub total_fuel_kg: f64,
    pub active_leg_idx: usize,
}

impl FlightPlan {
    pub fn build_regional(
        dep_icao: &str,
        dst_icao: &str,
        via_waypoints: Vec<NavWaypoint>,
        cruise_alt_ft: f64,
        cruise_tas_kt: f64,
        spec: &AircraftSpec,
        wind: &WindField,
    ) -> Result<Self, NavError> {
        if cruise_tas_kt <= 15.0 || !cruise_tas_kt.is_finite() {
            return Err(NavError::InvalidFlightPlan("cruise_tas_kt must be > 15 kt".into()));
        }
        let dep = get_airport_by_icao(dep_icao)
            .map_err(|e| NavError::InvalidFlightPlan(e.to_string()))?;
        let dst = get_airport_by_icao(dst_icao)
            .map_err(|e| NavError::InvalidFlightPlan(e.to_string()))?;

        let mut wps = Vec::with_capacity(via_waypoints.len() + 2);
        wps.push(NavWaypoint {
            ident: dep.icao.clone(),
            position: dep.datum,
            planned_alt_ft: dep.elevation_m * wd_math::M_TO_FT,
        });
        wps.extend(via_waypoints);
        wps.push(NavWaypoint {
            ident: dst.icao.clone(),
            position: dst.datum,
            planned_alt_ft: dst.elevation_m * wd_math::M_TO_FT,
        });

        let wind_from_rad = wind.aloft_from_deg.to_radians();
        let wind_spd_kt = wind.aloft_speed_mps * wd_math::MPS_TO_KT;
        let fuel_burn_kg_per_min = spec.propulsion.max_fuel_flow_kgps * 0.65 * 60.0;

        let mut legs = Vec::new();
        let mut total_dist = 0.0;
        let mut total_ete = 0.0;
        let mut total_fuel = 0.0;

        for pair in wps.windows(2) {
            let from = &pair[0];
            let to = &pair[1];
            let dist_nm = from.position.distance_m(to.position) * M_TO_NM;
            let course_deg = from.position.bearing_deg(to.position);
            let crs_rad = course_deg.to_radians();

            // Standard wind-triangle correction
            let sin_wca = ((wind_spd_kt / cruise_tas_kt) * (wind_from_rad - crs_rad).sin()).clamp(-0.85, 0.85);
            let wca_rad = sin_wca.asin();
            let hdg_deg = wrap_360(course_deg + wca_rad.to_degrees());
            let gs_kt = (cruise_tas_kt * wca_rad.cos() - wind_spd_kt * (wind_from_rad - crs_rad).cos()).max(15.0);
            let ete_min = (dist_nm / gs_kt) * 60.0;
            let leg_fuel = ete_min * fuel_burn_kg_per_min;

            total_dist += dist_nm;
            total_ete += ete_min;
            total_fuel += leg_fuel;

            legs.push(NavLeg {
                from: from.clone(),
                to: to.clone(),
                distance_nm: dist_nm,
                desired_track_true_deg: course_deg,
                wind_correction_deg: wca_rad.to_degrees(),
                heading_true_deg: hdg_deg,
                ground_speed_kt: gs_kt,
                ete_min,
                leg_fuel_kg: leg_fuel,
            });
        }

        Ok(Self {
            schema_version: 1,
            departure_icao: dep.icao,
            destination_icao: dst.icao,
            cruise_alt_ft,
            cruise_tas_kt,
            waypoints: wps,
            legs,
            total_distance_nm: total_dist,
            total_ete_min: total_ete,
            total_fuel_kg: total_fuel,
            active_leg_idx: 0,
        })
    }

    pub fn update_progress(&mut self, aircraft_geo: GeoPoint, current_gs_kt: f64) -> Option<LegProgress> {
        if self.legs.is_empty() {
            return None;
        }
        let leg = &self.legs[self.active_leg_idx];
        let dist_to_next_nm = aircraft_geo.distance_m(leg.to.position) * M_TO_NM;

        // Auto-sequence if within 0.45 NM of active waypoint and more legs remain
        if dist_to_next_nm < 0.45 && self.active_leg_idx + 1 < self.legs.len() {
            self.active_leg_idx += 1;
        }

        let leg = &self.legs[self.active_leg_idx];
        let dist_to_next_nm = aircraft_geo.distance_m(leg.to.position) * M_TO_NM;
        let brg_from_to_ac = leg.from.position.bearing_deg(aircraft_geo);
        let dist_from_ac_nm = leg.from.position.distance_m(aircraft_geo) * M_TO_NM;
        let angle_err = wrap_pi((brg_from_to_ac - leg.desired_track_true_deg).to_radians());
        let xtk_nm = (dist_from_ac_nm * angle_err.sin()).clamp(-50.0, 50.0);

        let bearing_to_next = aircraft_geo.bearing_deg(leg.to.position);
        let gs = current_gs_kt.max(25.0);
        let ete_next_min = (dist_to_next_nm / gs) * 60.0;

        // 3:1 rule of thumb for Top of Descent (3 NM per 1,000 ft altitude loss)
        let dest_alt = self.waypoints.last().map(|w| w.planned_alt_ft).unwrap_or(0.0);
        let alt_to_lose_ft = (aircraft_geo.alt_m * wd_math::M_TO_FT - dest_alt).max(0.0);
        let tod_nm = (alt_to_lose_ft / 1000.0) * 3.0;

        Some(LegProgress {
            active_leg_idx: self.active_leg_idx,
            dtk_true_deg: leg.desired_track_true_deg,
            bearing_to_next_deg: bearing_to_next,
            dist_to_next_nm,
            cross_track_error_nm: xtk_nm,
            ete_next_min,
            tod_distance_nm: tod_nm,
        })
    }
}
