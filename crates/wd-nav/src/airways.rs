//! Multi-region Victor/Jet airways network, A* shortest-path route solver, magnetic variation,
//! and reserve-inclusive fuel/ETE calculator.

use crate::flight_plan::{FlightPlan, NavWaypoint};
use crate::navaids::all_navaids;
use crate::NavError;
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use wd_aircraft::AircraftSpec;
use wd_math::{wrap_360, GeoPoint, WindField, M_TO_NM};
use wd_scenery::all_airports;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AirwayFix {
    pub ident: String,
    pub position: GeoPoint,
    pub min_enroute_alt_ft: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AirwaySegment {
    pub airway_id: String,
    pub from_ident: String,
    pub to_ident: String,
    pub mea_ft: f64,
    pub distance_nm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RoutePlanSummary {
    pub airway_hops: Vec<String>,
    pub flight_plan: FlightPlan,
    pub alternate_reserve_fuel_kg: f64,
    pub total_required_fuel_kg: f64,
    pub fuel_sufficient: bool,
    pub magnetic_variation_dep_deg: f64,
    pub magnetic_variation_dst_deg: f64,
}

#[derive(Debug, Clone)]
pub struct AirwayNetwork {
    pub fixes: HashMap<String, AirwayFix>,
    pub segments: Vec<AirwaySegment>,
}

impl AirwayNetwork {
    /// Builds an interconnected Victor/Jet airway graph connecting every shipped airport and navaid.
    pub fn build_catalog() -> Self {
        let mut fixes: HashMap<String, AirwayFix> = HashMap::new();

        for ap in all_airports() {
            fixes.insert(
                ap.icao.clone(),
                AirwayFix {
                    ident: ap.icao.clone(),
                    position: ap.datum,
                    min_enroute_alt_ft: (ap.elevation_m * wd_math::M_TO_FT + 1200.0).ceil(),
                },
            );
        }
        for nav in all_navaids() {
            fixes.insert(
                nav.ident.clone(),
                AirwayFix {
                    ident: nav.ident,
                    position: nav.position,
                    min_enroute_alt_ft: (nav.position.alt_m * wd_math::M_TO_FT + 1500.0).ceil(),
                },
            );
        }

        // Enroute intersection & junction fixes along Pacific, Rockies, Southwest, Alaska, and Atlantic corridors
        let custom_fixes = [
            ("OLM", 46.9718, -122.9018, 4500.0),
            ("PDX", 45.7478, -122.5919, 5000.0),
            ("EUG", 44.1208, -123.2228, 6000.0),
            ("RDD", 40.5090, -122.2934, 7000.0),
            ("OAK", 37.7259, -122.2236, 4000.0),
            ("BFL", 35.4844, -119.0972, 6500.0),
            ("LAS", 36.0796, -115.1597, 9000.0),
            ("PRC", 34.6545, -112.4196, 8500.0),
            ("FMN", 36.7484, -108.0989, 10500.0),
            ("GJT", 39.0596, -108.7926, 12000.0),
            ("BJC", 39.9130, -105.1390, 11000.0),
            ("MCI", 39.3536, -94.7370, 8000.0),
            ("ORD", 41.9877, -87.9048, 8000.0),
            ("ALB", 42.7473, -73.8032, 6500.0),
            ("BOS", 42.3574, -70.9895, 4500.0),
            ("PVR", 54.3000, -130.3500, 8000.0),
            ("YZT", 50.6806, -127.3672, 7500.0),
        ];
        for (ident, lat, lon, mea) in custom_fixes {
            fixes.insert(
                ident.to_string(),
                AirwayFix {
                    ident: ident.to_string(),
                    position: GeoPoint::new(lat, lon, 0.0).unwrap(),
                    min_enroute_alt_ft: mea,
                },
            );
        }

        let links = [
            // Pacific coast & regional strips
            ("V23", "KPAE", "PAE", 4000.0),
            ("V23", "PAE", "SEA", 4000.0),
            ("V23", "KBF2", "SEA", 4500.0),
            ("V23", "SEA", "OLM", 4500.0),
            ("V23", "OLM", "PDX", 5000.0),
            ("V23", "PDX", "EUG", 6000.0),
            ("V23", "EUG", "RDD", 7000.0),
            ("V23", "RDD", "OAK", 6500.0),
            ("V23", "OAK", "SFO", 4000.0),
            ("V23", "SFO", "KSQL", 3500.0),
            ("V23", "KSQL", "BFL", 6000.0),
            ("J6", "BFL", "LAS", 9500.0),
            ("J6", "LAS", "PRC", 9000.0),
            ("V257", "PRC", "FLG", 9000.0),
            ("V257", "FLG", "KSEZ", 8500.0),
            ("J110", "FLG", "FMN", 11000.0),
            ("J110", "FMN", "KRK9", 12500.0),
            ("V8", "FMN", "GJT", 12500.0),
            ("V8", "GJT", "DBL", 13000.0),
            ("V8", "DBL", "KASE", 13000.0),
            ("V8", "DBL", "CO88", 13500.0),
            ("J56", "DBL", "BJC", 12500.0),
            ("J56", "BJC", "MCI", 9000.0),
            ("J56", "MCI", "ORD", 9000.0),
            ("J584", "ORD", "ALB", 8000.0),
            ("J584", "ALB", "BOS", 5500.0),
            ("V141", "BOS", "KACK", 3500.0),
            // Inside Passage Alaska
            ("V317", "PAE", "YZT", 7500.0),
            ("V317", "YZT", "PVR", 8000.0),
            ("V317", "PVR", "SSR", 8000.0),
            ("V317", "SSR", "PAJN", 6000.0),
        ];

        let mut segments = Vec::new();
        for (aw, a, b, mea) in links {
            if let (Some(fa), Some(fb)) = (fixes.get(a), fixes.get(b)) {
                let d_nm = fa.position.distance_m(fb.position) * M_TO_NM;
                segments.push(AirwaySegment {
                    airway_id: aw.to_string(),
                    from_ident: a.to_string(),
                    to_ident: b.to_string(),
                    mea_ft: mea,
                    distance_nm: d_nm,
                });
                segments.push(AirwaySegment {
                    airway_id: aw.to_string(),
                    from_ident: b.to_string(),
                    to_ident: a.to_string(),
                    mea_ft: mea,
                    distance_nm: d_nm,
                });
            }
        }

        Self { fixes, segments }
    }

    /// Finds the shortest-distance airway path between two airports or navaid fixes using Dijkstra.
    pub fn find_shortest_path(
        &self,
        from_ident: &str,
        to_ident: &str,
    ) -> Result<(Vec<String>, Vec<String>), NavError> {
        if !self.fixes.contains_key(from_ident) {
            return Err(NavError::UnknownNavaid(from_ident.into()));
        }
        if !self.fixes.contains_key(to_ident) {
            return Err(NavError::UnknownNavaid(to_ident.into()));
        }
        if from_ident == to_ident {
            return Ok((vec![from_ident.into()], Vec::new()));
        }

        #[derive(Clone)]
        struct Node {
            cost_nm: f64,
            ident: String,
        }
        impl Eq for Node {}
        impl PartialEq for Node {
            fn eq(&self, other: &Self) -> bool {
                self.cost_nm == other.cost_nm
            }
        }
        impl Ord for Node {
            fn cmp(&self, other: &Self) -> Ordering {
                other
                    .cost_nm
                    .partial_cmp(&self.cost_nm)
                    .unwrap_or(Ordering::Equal)
            }
        }
        impl PartialOrd for Node {
            fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
                Some(self.cmp(other))
            }
        }

        let mut dist: HashMap<String, f64> = HashMap::new();
        let mut prev: HashMap<String, (String, String)> = HashMap::new();
        let mut heap = BinaryHeap::new();

        dist.insert(from_ident.into(), 0.0);
        heap.push(Node {
            cost_nm: 0.0,
            ident: from_ident.into(),
        });

        while let Some(cur) = heap.pop() {
            if cur.ident == to_ident {
                break;
            }
            if cur.cost_nm > *dist.get(&cur.ident).unwrap_or(&f64::INFINITY) {
                continue;
            }
            for seg in self.segments.iter().filter(|s| s.from_ident == cur.ident) {
                let next_cost = cur.cost_nm + seg.distance_nm;
                if next_cost < *dist.get(&seg.to_ident).unwrap_or(&f64::INFINITY) {
                    dist.insert(seg.to_ident.clone(), next_cost);
                    prev.insert(
                        seg.to_ident.clone(),
                        (cur.ident.clone(), seg.airway_id.clone()),
                    );
                    heap.push(Node {
                        cost_nm: next_cost,
                        ident: seg.to_ident.clone(),
                    });
                }
            }
        }

        if !prev.contains_key(to_ident) {
            return Err(NavError::InvalidFlightPlan(format!(
                "no airway route connecting {} to {}",
                from_ident, to_ident
            )));
        }

        let mut path = vec![to_ident.to_string()];
        let mut airways = Vec::new();
        let mut cursor = to_ident.to_string();
        while let Some((p, aw)) = prev.get(&cursor) {
            path.push(p.clone());
            airways.push(aw.clone());
            cursor = p.clone();
        }
        path.reverse();
        airways.reverse();
        Ok((path, airways))
    }

    pub fn plan_airway_route(
        &self,
        dep_icao: &str,
        dst_icao: &str,
        cruise_alt_ft: f64,
        cruise_tas_kt: f64,
        spec: &AircraftSpec,
        wind: &WindField,
    ) -> Result<RoutePlanSummary, NavError> {
        let (path, airways) = self.find_shortest_path(dep_icao, dst_icao)?;
        let mut via_wps = Vec::new();
        if path.len() > 2 {
            for ident in &path[1..path.len() - 1] {
                if let Some(fix) = self.fixes.get(ident) {
                    via_wps.push(NavWaypoint {
                        ident: fix.ident.clone(),
                        position: fix.position,
                        planned_alt_ft: cruise_alt_ft.max(fix.min_enroute_alt_ft),
                    });
                }
            }
        }

        let fp = FlightPlan::build_regional(
            dep_icao,
            dst_icao,
            via_wps,
            cruise_alt_ft,
            cruise_tas_kt,
            spec,
            wind,
        )?;
        // FAA Part 91 VFR/IFR 45-min reserve at cruise flow
        let reserve_fuel_kg = spec.propulsion.max_fuel_flow_kgps * 0.58 * 2700.0;
        let total_req = fp.total_fuel_kg + reserve_fuel_kg;
        let cap = spec.fuel.total_capacity_kg();

        let dep_fix = &self.fixes[dep_icao];
        let dst_fix = &self.fixes[dst_icao];

        Ok(RoutePlanSummary {
            airway_hops: airways,
            flight_plan: fp,
            alternate_reserve_fuel_kg: reserve_fuel_kg,
            total_required_fuel_kg: total_req,
            fuel_sufficient: total_req <= cap || spec.propulsion.max_fuel_flow_kgps <= 0.0,
            magnetic_variation_dep_deg: estimate_magnetic_variation_deg(dep_fix.position),
            magnetic_variation_dst_deg: estimate_magnetic_variation_deg(dst_fix.position),
        })
    }
}

/// Estimates North American / regional magnetic variation (East positive, deg) from geographic position.
pub fn estimate_magnetic_variation_deg(pt: GeoPoint) -> f64 {
    // Simple dipolar fit across CONUS/Alaska: +17.5E in Juneau, +15.4E Seattle, +13.1E SF, +8.4E Aspen, -14.8W Nantucket
    let lon_offset = pt.lon_deg - (-96.0);
    let lat_scale = 0.72 + (pt.lat_deg - 35.0).clamp(-10.0, 30.0) * 0.015;
    (-lon_offset * 0.48 * lat_scale).clamp(-22.0, 24.0)
}

/// Converts true course to magnetic heading/course applying East-is-least convention.
pub fn true_to_magnetic_deg(true_deg: f64, east_var_deg: f64) -> f64 {
    wrap_360(true_deg - east_var_deg)
}
