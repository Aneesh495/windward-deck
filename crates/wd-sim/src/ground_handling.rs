//! Ground handling operations: pushback tractor steering, wheel chocks/tie-downs,
//! crosswind weathercocking yaw torque, and aerotow rope catenary tension physics.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GroundServiceMode {
    #[default]
    ChocksRemovedReady,
    ChockedAndTiedDown,
    PushbackStraight,
    PushbackTurnLeft,
    PushbackTurnRight,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GroundHandlingState {
    pub service_mode: GroundServiceMode,
    pub pushback_speed_mps: f64,
    pub runway_contamination_water_mm: f64,
    pub aerotow_cable_length_m: f64,
    pub aerotow_tug_pos_ned_m: DVec3,
    pub aerotow_tug_vel_ned_mps: DVec3,
}

impl Default for GroundHandlingState {
    fn default() -> Self {
        Self {
            service_mode: GroundServiceMode::ChocksRemovedReady,
            pushback_speed_mps: 2.2,
            runway_contamination_water_mm: 0.0,
            aerotow_cable_length_m: 60.0,
            aerotow_tug_pos_ned_m: DVec3::new(60.0, 0.0, 0.0),
            aerotow_tug_vel_ned_mps: DVec3::ZERO,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GroundHandlingForces {
    pub pushback_force_body_n: DVec3,
    pub pushback_yaw_moment_nm: f64,
    pub aerotow_force_ned_n: DVec3,
    pub weathercock_yaw_moment_nm: f64,
    pub hydroplaning_mu_scale: f64,
}

impl GroundHandlingState {
    /// Evaluates external ground forces (chocks/pushback/hydroplaning/weathercock/aerotow).
    pub fn evaluate_forces(
        &self,
        spec: &AircraftSpec,
        pos_ned: DVec3,
        vel_ned: DVec3,
        wind_ned: DVec3,
        yaw_rad: f64,
        tas_mps: f64,
        on_ground: bool,
        tow_connected: bool,
    ) -> GroundHandlingForces {
        let mut push_f = DVec3::ZERO;
        let mut push_mz = 0.0;

        if on_ground {
            let fwd_spd = vel_ned.x * yaw_rad.cos() + vel_ned.y * yaw_rad.sin();
            match self.service_mode {
                GroundServiceMode::ChockedAndTiedDown => {
                    // Stiff chock holding force resisting longitudinal roll
                    push_f.x = -fwd_spd * spec.mass.empty_mass_kg * 18.0;
                }
                GroundServiceMode::PushbackStraight
                | GroundServiceMode::PushbackTurnLeft
                | GroundServiceMode::PushbackTurnRight => {
                    let tgt_v = -self.pushback_speed_mps;
                    let v_err = tgt_v - fwd_spd;
                    push_f.x = (v_err * spec.mass.empty_mass_kg * 4.5).clamp(-35_000.0, 35_000.0);
                    let steer = match self.service_mode {
                        GroundServiceMode::PushbackTurnLeft => -0.35,
                        GroundServiceMode::PushbackTurnRight => 0.35,
                        _ => 0.0,
                    };
                    push_mz = steer * spec.mass.izz_kgm2 * 0.45;
                }
                GroundServiceMode::ChocksRemovedReady => {}
            }
        }

        // Crosswind weathercock tendency around vertical fin on ground roll
        let rel_air_n = wind_ned.x - vel_ned.x;
        let rel_air_e = wind_ned.y - vel_ned.y;
        let cross_wind = -rel_air_n * yaw_rad.sin() + rel_air_e * yaw_rad.cos();
        let weathercock_mz = if on_ground && tas_mps > 2.0 {
            cross_wind * tas_mps * (spec.aero.wing_area_m2 * 0.45)
        } else {
            0.0
        };

        // NASA dynamic hydroplaning speed formula approximation: Vp_kt ~ 9 * sqrt(tire_psi ~ 45) ~ 60 kt (~31 m/s)
        let gs = vel_ned.x.hypot(vel_ned.y);
        let hydro_scale = if self.runway_contamination_water_mm >= 2.0 && gs > 18.0 {
            let v_crit = 28.0 - (self.runway_contamination_water_mm * 0.4).min(8.0);
            let over = ((gs - v_crit) / 14.0).clamp(0.0, 1.0);
            1.0 - over * 0.72
        } else {
            1.0
        };

        // Glider / banner aerotow spring-damper rope in NED
        let tow_f = if tow_connected {
            let to_tug = self.aerotow_tug_pos_ned_m - pos_ned;
            let dist = to_tug.length();
            if dist > self.aerotow_cable_length_m && dist > 1.0 {
                let stretch = dist - self.aerotow_cable_length_m;
                let dir = to_tug / dist;
                let rel_v = (self.aerotow_tug_vel_ned_mps - vel_ned).dot(dir);
                let tension = (stretch * 1400.0 + rel_v * 350.0).clamp(0.0, 9500.0);
                dir * tension
            } else {
                DVec3::ZERO
            }
        } else {
            DVec3::ZERO
        };

        GroundHandlingForces {
            pushback_force_body_n: push_f,
            pushback_yaw_moment_nm: push_mz,
            aerotow_force_ned_n: tow_f,
            weathercock_yaw_moment_nm: weathercock_mz,
            hydroplaning_mu_scale: hydro_scale,
        }
    }
}
