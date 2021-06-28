//! Procedural 3D airport scenery props: animated windsock, beacon tower, hangars, fuel farm, trees.

use crate::airports::RegionId;
use crate::terrain::SceneryWorld;
use serde::{Deserialize, Serialize};
use wd_math::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PropKind {
    WindsockPole,
    AirportBeacon,
    FuelTank,
    Hangar,
    ConiferTree,
    RedRockBoulder,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneryProp {
    pub kind: PropKind,
    pub north_m: f32,
    pub east_m: f32,
    pub elevation_m: f32,
    pub scale: f32,
    pub color: [f32; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WindsockPose {
    pub north_m: f32,
    pub east_m: f32,
    pub elevation_m: f32,
    /// Direction the wind is blowing TO (radians clockwise from North).
    pub downwind_azim_rad: f32,
    /// Extension angle from vertical droop (`0.0` calm droop, `1.57` horizontal stiff wind >= 15 kt).
    pub inflation_angle_rad: f32,
}

impl SceneryWorld {
    /// Generates airport props clear of runways and taxiways.
    pub fn generate_props(&self) -> Vec<SceneryProp> {
        let mut props = Vec::new();
        let rwy = self.airport.primary_runway();
        let hdg = rwy.end_a.heading_true_deg.to_radians();
        let rn = -hdg.sin();
        let re = hdg.cos();
        let dn = hdg.cos();
        let de = hdg.sin();

        // Windsock near runway midpoint on the side
        let ws_n = 0.5 * (rwy.end_a.threshold_north_m + rwy.end_b.threshold_north_m) + rn * (rwy.width_m + 34.0);
        let ws_e = 0.5 * (rwy.end_a.threshold_east_m + rwy.end_b.threshold_east_m) + re * (rwy.width_m + 34.0);
        props.push(SceneryProp {
            kind: PropKind::WindsockPole,
            north_m: ws_n as f32,
            east_m: ws_e as f32,
            elevation_m: self.elevation_at(ws_n, ws_e) as f32,
            scale: 1.0,
            color: [0.96, 0.42, 0.12],
        });

        // Rotating civilian land airport beacon near tower (shifted clear of any runway if needed)
        let mut bn = self.airport.tower_ned_m.x;
        let mut be = self.airport.tower_ned_m.y;
        let mut b_elev = -self.airport.tower_ned_m.z;
        if self.airport.runways.iter().any(|r| r.contains_point(bn, be, 28.0)) {
            bn = ws_n + dn * 120.0 + rn * 24.0;
            be = ws_e + de * 120.0 + re * 24.0;
            b_elev = self.elevation_at(bn, be);
        }
        props.push(SceneryProp {
            kind: PropKind::AirportBeacon,
            north_m: bn as f32,
            east_m: be as f32,
            elevation_m: b_elev as f32,
            scale: 1.0,
            color: [0.22, 0.96, 0.48],
        });

        // Fuel tanks & hangars near parking stands
        for stand in &self.airport.parking_stands {
            let fn_pos = stand.north_m - dn * 45.0 + rn * 28.0;
            let fe_pos = stand.east_m - de * 45.0 + re * 28.0;
            props.push(SceneryProp {
                kind: PropKind::FuelTank,
                north_m: fn_pos as f32,
                east_m: fe_pos as f32,
                elevation_m: stand.elevation_m as f32,
                scale: 1.0,
                color: [0.86, 0.88, 0.90],
            });
            props.push(SceneryProp {
                kind: PropKind::Hangar,
                north_m: (stand.north_m + 48.0) as f32,
                east_m: (stand.east_m - 42.0) as f32,
                elevation_m: stand.elevation_m as f32,
                scale: 1.0,
                color: [0.42, 0.48, 0.56],
            });
        }

        // Biome-appropriate perimeter vegetation / boulders around airport plateau
        let tree_kind = match self.airport.region {
            RegionId::SouthwestMesa => PropKind::RedRockBoulder,
            _ => PropKind::ConiferTree,
        };
        let tree_col = match self.airport.region {
            RegionId::SouthwestMesa => [0.64, 0.31, 0.18],
            RegionId::AlaskaFjord | RegionId::RockyMountainAlpine => [0.12, 0.25, 0.15],
            _ => [0.16, 0.34, 0.17],
        };

        for idx in 0..48 {
            let angle = (idx as f64 / 48.0) * std::f64::consts::TAU;
            let radius = 1480.0 + ((idx * 173) % 900) as f64;
            let n = angle.cos() * radius;
            let e = angle.sin() * radius;
            if self.airport.runways.iter().any(|r| r.contains_point(n, e, 160.0)) {
                continue;
            }
            let h = self.elevation_at(n, e);
            if h <= 1.2 {
                continue;
            }
            props.push(SceneryProp {
                kind: tree_kind,
                north_m: n as f32,
                east_m: e as f32,
                elevation_m: h as f32,
                scale: 0.85 + ((idx % 5) as f32) * 0.22,
                color: tree_col,
            });
        }
        props.retain(|p| {
            !self
                .airport
                .runways
                .iter()
                .any(|r| r.contains_point(p.north_m as f64, p.east_m as f64, 22.0))
        });
        props
    }

    pub fn compute_windsock_pose(&self, wind_from_deg: f64, wind_speed_mps: f64) -> WindsockPose {
        let rwy = self.airport.primary_runway();
        let hdg = rwy.end_a.heading_true_deg.to_radians();
        let rn = -hdg.sin();
        let re = hdg.cos();
        let ws_n = 0.5 * (rwy.end_a.threshold_north_m + rwy.end_b.threshold_north_m) + rn * (rwy.width_m + 34.0);
        let ws_e = 0.5 * (rwy.end_a.threshold_east_m + rwy.end_b.threshold_east_m) + re * (rwy.width_m + 34.0);
        let downwind_rad = (wind_from_deg + 180.0).to_radians() as f32;
        // 15 kt (~7.7 m/s) extends sock horizontally (~1.5 rad from vertical)
        let infl = ((wind_speed_mps / 7.7).clamp(0.05, 1.0) * 1.48) as f32;
        WindsockPose {
            north_m: ws_n as f32,
            east_m: ws_e as f32,
            elevation_m: self.elevation_at(ws_n, ws_e) as f32,
            downwind_azim_rad: downwind_rad,
            inflation_angle_rad: infl,
        }
    }
}

pub fn windsock_tip_offset_yup(pose: &WindsockPose, sock_len: f32) -> Vec3 {
    let horiz = sock_len * pose.inflation_angle_rad.sin();
    let drop = -sock_len * pose.inflation_angle_rad.cos();
    let dn = pose.downwind_azim_rad.cos() * horiz;
    let de = pose.downwind_azim_rad.sin() * horiz;
    Vec3::new(de, drop, -dn)
}
