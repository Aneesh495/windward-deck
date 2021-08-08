//! Closed-circuit AI pattern traffic generator and runway incursion conflict monitor.

use serde::{Deserialize, Serialize};
use wd_math::{wrap_360, DVec3};
use wd_scenery::AirportSpec;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PatternLeg {
    Upwind,
    Crosswind,
    Downwind,
    Base,
    Final,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrafficAircraft {
    pub callsign: String,
    pub aircraft_type: String,
    pub pos_ned_m: DVec3,
    pub vel_ned_mps: DVec3,
    pub heading_deg: f64,
    pub speed_kt: f64,
    pub leg: PatternLeg,
    pub distance_to_threshold_m: f64,
    phase_dist_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunwayIncursionAlert {
    pub active: bool,
    pub severity: String,
    pub message: String,
}

#[derive(Debug, Clone)]
pub struct TrafficPatternManager {
    pub airport: AirportSpec,
    pub pattern_alt_agl_m: f64,
    pub traffic: Vec<TrafficAircraft>,
}

impl TrafficPatternManager {
    pub fn seed_for_airport(airport: AirportSpec) -> Self {
        let mut mgr = Self {
            airport,
            pattern_alt_agl_m: 305.0, // 1000 ft AGL TPA
            traffic: Vec::new(),
        };
        let specs = [
            ("N314TS", "C172", PatternLeg::Downwind, 95.0, 600.0),
            ("N882CP", "SR22", PatternLeg::Final, 85.0, 900.0),
            ("N52H", "R44", PatternLeg::Base, 70.0, 300.0),
        ];
        for (cs, typ, leg, kt, dist) in specs {
            let mut ac = TrafficAircraft {
                callsign: cs.into(),
                aircraft_type: typ.into(),
                pos_ned_m: DVec3::ZERO,
                vel_ned_mps: DVec3::ZERO,
                heading_deg: 0.0,
                speed_kt: kt,
                leg,
                distance_to_threshold_m: 4000.0,
                phase_dist_m: dist,
            };
            mgr.reposition_on_circuit(&mut ac);
            mgr.traffic.push(ac);
        }
        mgr
    }

    pub fn step(&mut self, dt: f64) {
        for i in 0..self.traffic.len() {
            let spd_mps = self.traffic[i].speed_kt * 0.514444;
            self.traffic[i].phase_dist_m += spd_mps * dt;
            let max_leg = match self.traffic[i].leg {
                PatternLeg::Upwind => 1800.0,
                PatternLeg::Crosswind => 1300.0,
                PatternLeg::Downwind => 3600.0,
                PatternLeg::Base => 1300.0,
                PatternLeg::Final => 2400.0,
            };
            if self.traffic[i].phase_dist_m >= max_leg {
                self.traffic[i].phase_dist_m -= max_leg;
                self.traffic[i].leg = match self.traffic[i].leg {
                    PatternLeg::Upwind => PatternLeg::Crosswind,
                    PatternLeg::Crosswind => PatternLeg::Downwind,
                    PatternLeg::Downwind => PatternLeg::Base,
                    PatternLeg::Base => PatternLeg::Final,
                    PatternLeg::Final => PatternLeg::Upwind,
                };
            }
            let mut clone = self.traffic[i].clone();
            self.reposition_on_circuit(&mut clone);
            self.traffic[i] = clone;
        }
    }

    fn reposition_on_circuit(&self, ac: &mut TrafficAircraft) {
        let rwy = self.airport.primary_runway();
        let hdg_deg = rwy.end_a.heading_true_deg;
        let hdg = hdg_deg.to_radians();
        let dn = hdg.cos();
        let de = hdg.sin();
        // Left traffic lateral unit vector (90 deg left of runway heading)
        let ln = de;
        let le = -dn;

        let thr_n = rwy.end_a.threshold_north_m;
        let thr_e = rwy.end_a.threshold_east_m;
        let dep_n = rwy.end_b.threshold_north_m;
        let dep_e = rwy.end_b.threshold_east_m;
        let tpa_msl = self.airport.elevation_m + self.pattern_alt_agl_m;
        let s = ac.phase_dist_m;

        let (n, e, alt_m, crs_deg, vz_down) = match ac.leg {
            PatternLeg::Upwind => {
                let f = (s / 1800.0).clamp(0.0, 1.0);
                let alt = self.airport.elevation_m + 30.0 + f * (self.pattern_alt_agl_m - 30.0);
                (dep_n + dn * s, dep_e + de * s, alt, hdg_deg, -3.5)
            }
            PatternLeg::Crosswind => {
                let start_n = dep_n + dn * 1800.0;
                let start_e = dep_e + de * 1800.0;
                (start_n + ln * s, start_e + le * s, tpa_msl, wrap_360(hdg_deg - 90.0), 0.0)
            }
            PatternLeg::Downwind => {
                let start_n = dep_n + dn * 1800.0 + ln * 1300.0;
                let start_e = dep_e + de * 1800.0 + le * 1300.0;
                (start_n - dn * s, start_e - de * s, tpa_msl, wrap_360(hdg_deg + 180.0), 0.0)
            }
            PatternLeg::Base => {
                let f = (s / 1300.0).clamp(0.0, 1.0);
                let start_n = thr_n - dn * 2400.0 + ln * 1300.0;
                let start_e = thr_e - de * 2400.0 + le * 1300.0;
                let alt = tpa_msl - f * 150.0;
                (start_n - ln * s, start_e - le * s, alt, wrap_360(hdg_deg + 90.0), 2.5)
            }
            PatternLeg::Final => {
                let f = (s / 2400.0).clamp(0.0, 1.0);
                let rem = (2400.0 - s).max(0.0);
                let alt = self.airport.elevation_m + (1.0 - f) * 155.0 + 15.0;
                (thr_n - dn * rem, thr_e - de * rem, alt, hdg_deg, 3.0)
            }
        };

        let spd_mps = ac.speed_kt * 0.514444;
        let cr = crs_deg.to_radians();
        ac.pos_ned_m = DVec3::new(n, e, -alt_m);
        ac.vel_ned_mps = DVec3::new(cr.cos() * spd_mps, cr.sin() * spd_mps, vz_down);
        ac.heading_deg = crs_deg;
        ac.distance_to_threshold_m = (n - thr_n).hypot(e - thr_e);
    }

    pub fn check_ownship_runway_incursion(
        &self,
        own_pos_ned: DVec3,
        own_on_ground: bool,
        cleared_for_takeoff_or_land: bool,
    ) -> RunwayIncursionAlert {
        let on_rwy = self
            .airport
            .runways
            .iter()
            .any(|r| r.contains_point(own_pos_ned.x, own_pos_ned.y, 4.0));
        if on_rwy && own_on_ground && !cleared_for_takeoff_or_land {
            return RunwayIncursionAlert {
                active: true,
                severity: "WARNING".into(),
                message: "RUNWAY INCURSION: Active runway entered without tower clearance.".into(),
            };
        }
        RunwayIncursionAlert {
            active: false,
            severity: "NONE".into(),
            message: String::new(),
        }
    }
}
