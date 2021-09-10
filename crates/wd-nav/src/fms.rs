//! Flight Management System (FMS): active LNAV/VNAV leg sequencing, Direct-To override,
//! Top-of-Descent scheduler, and fuel-over-destination (EFOB) estimator.

use crate::flight_plan::{FlightPlan, NavWaypoint};
use serde::{Deserialize, Serialize};
use wd_math::{wrap_360, wrap_pi, GeoPoint, LocalTangentFrame, DEG_TO_RAD, M_TO_NM, RAD_TO_DEG};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FmsGuidanceOutput {
    pub active_leg_index: usize,
    pub from_ident: String,
    pub to_ident: String,
    pub desired_track_deg: f64,
    pub distance_to_go_nm: f64,
    pub cross_track_error_nm: f64,
    pub vertical_deviation_ft: f64,
    pub required_vsi_fpm: f64,
    pub ete_to_waypoint_min: f64,
    pub eta_total_remaining_min: f64,
    pub estimated_fuel_on_board_dest_kg: f64,
    pub top_of_descent_dist_nm: f64,
    pub route_complete: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightManagementSystem {
    pub plan: FlightPlan,
    pub direct_to_override: Option<NavWaypoint>,
    pub missed_approach_armed: bool,
    pub sequencer_turn_anticipation_nm: f64,
    pub route_complete: bool,
}

impl FlightManagementSystem {
    pub fn from_plan(plan: FlightPlan) -> Self {
        Self {
            plan,
            direct_to_override: None,
            missed_approach_armed: false,
            sequencer_turn_anticipation_nm: 0.45,
            route_complete: false,
        }
    }

    pub fn activate_direct_to(&mut self, waypoint: NavWaypoint) {
        self.direct_to_override = Some(waypoint);
        self.route_complete = false;
    }

    pub fn cancel_direct_to(&mut self) {
        self.direct_to_override = None;
    }

    pub fn advance_leg(&mut self) {
        if self.plan.active_leg_idx + 1 < self.plan.legs.len() {
            self.plan.active_leg_idx += 1;
        } else {
            self.route_complete = true;
        }
    }

    pub fn step_guidance(
        &mut self,
        own_geo: GeoPoint,
        current_alt_ft: f64,
        ground_speed_kt: f64,
        current_fuel_kg: f64,
        current_fuel_flow_kgph: f64,
    ) -> FmsGuidanceOutput {
        let gs = ground_speed_kt.max(35.0);

        if let Some(dto) = self.direct_to_override.clone() {
            let brg = true_bearing_deg(own_geo, dto.position);
            let dist_nm = own_geo.distance_m(dto.position) * M_TO_NM;
            let ete_min = (dist_nm / gs) * 60.0;
            if dist_nm < self.sequencer_turn_anticipation_nm {
                self.direct_to_override = None;
            }
            let fuel_burn = current_fuel_flow_kgph * (ete_min / 60.0);
            return FmsGuidanceOutput {
                active_leg_index: self.plan.active_leg_idx,
                from_ident: "PPOS".into(),
                to_ident: dto.ident.clone(),
                desired_track_deg: brg,
                distance_to_go_nm: dist_nm,
                cross_track_error_nm: 0.0,
                vertical_deviation_ft: dto.planned_alt_ft - current_alt_ft,
                required_vsi_fpm: 0.0,
                ete_to_waypoint_min: ete_min,
                eta_total_remaining_min: ete_min,
                estimated_fuel_on_board_dest_kg: (current_fuel_kg - fuel_burn).max(0.0),
                top_of_descent_dist_nm: (current_alt_ft - dto.planned_alt_ft).max(0.0) / 318.0,
                route_complete: self.route_complete,
            };
        }

        if self.plan.legs.is_empty() {
            return FmsGuidanceOutput {
                active_leg_index: 0,
                from_ident: self.plan.departure_icao.clone(),
                to_ident: self.plan.destination_icao.clone(),
                desired_track_deg: 360.0,
                distance_to_go_nm: 0.0,
                cross_track_error_nm: 0.0,
                vertical_deviation_ft: 0.0,
                required_vsi_fpm: 0.0,
                ete_to_waypoint_min: 0.0,
                eta_total_remaining_min: 0.0,
                estimated_fuel_on_board_dest_kg: current_fuel_kg,
                top_of_descent_dist_nm: 0.0,
                route_complete: true,
            };
        }

        let leg = &self.plan.legs[self.plan.active_leg_idx.min(self.plan.legs.len() - 1)];
        let dtk = true_bearing_deg(leg.from.position, leg.to.position);
        let frame = LocalTangentFrame::new(leg.from.position);
        let ned_own = frame.geo_to_ned(own_geo);
        let ned_to = frame.geo_to_ned(leg.to.position);

        let seg_len = ned_to.x.hypot(ned_to.y).max(1.0);
        let u_n = ned_to.x / seg_len;
        let u_e = ned_to.y / seg_len;
        // Right normal vector (-u_e, u_n) -> cross_track > 0 means right of course
        let xtk_nm = (-u_e * ned_own.x + u_n * ned_own.y) * M_TO_NM;
        let dist_nm = own_geo.distance_m(leg.to.position) * M_TO_NM;

        // Auto-sequence when within turn anticipation radius
        if dist_nm <= self.sequencer_turn_anticipation_nm {
            if self.plan.active_leg_idx + 1 < self.plan.legs.len() {
                self.plan.active_leg_idx += 1;
            } else {
                self.route_complete = true;
            }
        }

        let active_leg = &self.plan.legs[self.plan.active_leg_idx.min(self.plan.legs.len() - 1)];
        let mut remaining_dist_nm = own_geo.distance_m(active_leg.to.position) * M_TO_NM;
        for rem in self.plan.legs.iter().skip(self.plan.active_leg_idx + 1) {
            remaining_dist_nm += rem.distance_nm;
        }
        let ete_wp_min = ((own_geo.distance_m(active_leg.to.position) * M_TO_NM) / gs) * 60.0;
        let eta_tot_min = (remaining_dist_nm / gs) * 60.0;
        let fuel_rem = (current_fuel_kg - current_fuel_flow_kgph * (eta_tot_min / 60.0)).max(0.0);

        let dest_alt_ft = self
            .plan
            .waypoints
            .last()
            .map(|w| w.planned_alt_ft)
            .unwrap_or(0.0);
        let tod_nm = ((current_alt_ft - dest_alt_ft).max(0.0) / 1000.0) * 3.1;
        let vnav_target_alt = if remaining_dist_nm <= tod_nm {
            let frac = (remaining_dist_nm / tod_nm.max(0.5)).clamp(0.0, 1.0);
            dest_alt_ft + (current_alt_ft - dest_alt_ft).max(0.0) * frac
        } else {
            active_leg.to.planned_alt_ft
        };
        let req_vsi = if remaining_dist_nm <= tod_nm + 1.0 && eta_tot_min > 0.2 {
            ((dest_alt_ft - current_alt_ft) / eta_tot_min).clamp(-2200.0, 1500.0)
        } else {
            0.0
        };

        let brg_err_rad = wrap_pi((true_bearing_deg(own_geo, active_leg.to.position) - dtk) * DEG_TO_RAD);
        let _ = brg_err_rad * RAD_TO_DEG;

        FmsGuidanceOutput {
            active_leg_index: self.plan.active_leg_idx,
            from_ident: active_leg.from.ident.clone(),
            to_ident: active_leg.to.ident.clone(),
            desired_track_deg: dtk,
            distance_to_go_nm: dist_nm,
            cross_track_error_nm: xtk_nm,
            vertical_deviation_ft: vnav_target_alt - current_alt_ft,
            required_vsi_fpm: req_vsi,
            ete_to_waypoint_min: ete_wp_min,
            eta_total_remaining_min: eta_tot_min,
            estimated_fuel_on_board_dest_kg: fuel_rem,
            top_of_descent_dist_nm: tod_nm,
            route_complete: self.route_complete,
        }
    }
}

fn true_bearing_deg(from: GeoPoint, to: GeoPoint) -> f64 {
    let lat1 = from.lat_deg.to_radians();
    let lat2 = to.lat_deg.to_radians();
    let dlon = (to.lon_deg - from.lon_deg).to_radians();
    let y = dlon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * dlon.cos();
    wrap_360(y.atan2(x).to_degrees())
}
