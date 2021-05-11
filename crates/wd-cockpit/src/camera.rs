//! Decoupled camera modes (Cockpit, External Chase, Orbit Free-Look, Tower, Wingtip) with origin rebase.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_controls::HeadLookState;
use wd_math::{DQuat, DVec3, EulerAngles, Mat4, RebaseFrame, Vec3};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CameraMode {
    #[default]
    Cockpit,
    ExternalChase,
    OrbitFreeLook,
    TowerCam,
    WingtipCam,
}

impl CameraMode {
    pub fn next(self) -> Self {
        match self {
            Self::Cockpit => Self::ExternalChase,
            Self::ExternalChase => Self::OrbitFreeLook,
            Self::OrbitFreeLook => Self::TowerCam,
            Self::TowerCam => Self::WingtipCam,
            Self::WingtipCam => Self::Cockpit,
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Cockpit => "Cockpit (1st Person)",
            Self::ExternalChase => "External Chase",
            Self::OrbitFreeLook => "External Orbit Free-Look",
            Self::TowerCam => "Airport Tower",
            Self::WingtipCam => "Wingtip Cam",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CameraPose {
    pub eye_rebased_yup: Vec3,
    pub target_rebased_yup: Vec3,
    pub up_yup: Vec3,
    pub fov_y_rad: f32,
}

impl CameraPose {
    pub fn view_matrix(self) -> Mat4 {
        Mat4::look_at_rh(self.eye_rebased_yup, self.target_rebased_yup, self.up_yup)
    }

    pub fn proj_matrix(self, aspect: f32) -> Mat4 {
        Mat4::perspective_rh(self.fov_y_rad, aspect, 0.25, 42_000.0)
    }
}

#[derive(Debug, Clone)]
pub struct CockpitCamera {
    pub mode: CameraMode,
    pub orbit_yaw_rad: f64,
    pub orbit_pitch_rad: f64,
    pub orbit_distance_scale: f64,
    pub tower_pos_ned: DVec3,
    smooth_chase_eye_ned: Option<DVec3>,
}

impl Default for CockpitCamera {
    fn default() -> Self {
        Self {
            mode: CameraMode::ExternalChase,
            orbit_yaw_rad: 0.35,
            orbit_pitch_rad: 0.18,
            orbit_distance_scale: 1.0,
            tower_pos_ned: DVec3::new(140.0, 210.0, -45.0),
            smooth_chase_eye_ned: None,
        }
    }
}

impl CockpitCamera {
    pub fn compute_pose(
        &mut self,
        spec: &AircraftSpec,
        aircraft_pos_ned: DVec3,
        attitude: DQuat,
        head_look: &HeadLookState,
        rebase: &RebaseFrame,
        dt_render: f64,
    ) -> CameraPose {
        let up_default = Vec3::Y;
        match self.mode {
            CameraMode::Cockpit => {
                let eye_body = spec.limits.cockpit_eye_body_m + head_look.offset_body_m;
                let eye_ned = aircraft_pos_ned + attitude.rotate_body_to_world(eye_body);
                let look_q = DQuat::from_euler(EulerAngles::new(
                    head_look.roll_rad,
                    head_look.pitch_rad,
                    head_look.yaw_rad,
                ));
                let fwd_body = look_q.rotate_body_to_world(DVec3::X);
                let up_body = look_q.rotate_body_to_world(-DVec3::Z);
                let target_ned = eye_ned + attitude.rotate_body_to_world(fwd_body * 50.0);
                let up_yup = attitude.rotate_body_to_world(up_body).ned_to_render_yup().normalized();
                CameraPose {
                    eye_rebased_yup: rebase.to_render_yup(eye_ned),
                    target_rebased_yup: rebase.to_render_yup(target_ned),
                    up_yup,
                    fov_y_rad: 62.0_f32.to_radians(),
                }
            }
            CameraMode::ExternalChase => {
                let dist = spec.limits.chase_distance_m * self.orbit_distance_scale;
                let euler = attitude.to_euler();
                let level_yaw = DQuat::from_euler(EulerAngles::new(0.0, 0.0, euler.yaw));
                let desired_eye_ned = aircraft_pos_ned
                    + level_yaw.rotate_body_to_world(DVec3::new(-dist, 0.0, -dist * 0.24));
                let alpha = (dt_render * 7.5).clamp(0.05, 1.0);
                let eye_ned = match self.smooth_chase_eye_ned {
                    Some(prev) => prev.lerp(desired_eye_ned, alpha),
                    None => desired_eye_ned,
                };
                self.smooth_chase_eye_ned = Some(eye_ned);
                let target_ned = aircraft_pos_ned + level_yaw.rotate_body_to_world(DVec3::new(6.0, 0.0, -0.5));
                CameraPose {
                    eye_rebased_yup: rebase.to_render_yup(eye_ned),
                    target_rebased_yup: rebase.to_render_yup(target_ned),
                    up_yup: up_default,
                    fov_y_rad: 54.0_f32.to_radians(),
                }
            }
            CameraMode::OrbitFreeLook => {
                let dist = spec.limits.chase_distance_m * 1.15 * self.orbit_distance_scale;
                let yaw = self.orbit_yaw_rad + head_look.yaw_rad;
                let pitch = (self.orbit_pitch_rad + head_look.pitch_rad).clamp(-1.1, 1.35);
                let offset_ned = DVec3::new(
                    -dist * pitch.cos() * yaw.cos(),
                    -dist * pitch.cos() * yaw.sin(),
                    -dist * pitch.sin(),
                );
                let eye_ned = aircraft_pos_ned + offset_ned;
                CameraPose {
                    eye_rebased_yup: rebase.to_render_yup(eye_ned),
                    target_rebased_yup: rebase.to_render_yup(aircraft_pos_ned),
                    up_yup: up_default,
                    fov_y_rad: 52.0_f32.to_radians(),
                }
            }
            CameraMode::TowerCam => CameraPose {
                eye_rebased_yup: rebase.to_render_yup(self.tower_pos_ned),
                target_rebased_yup: rebase.to_render_yup(aircraft_pos_ned),
                up_yup: up_default,
                fov_y_rad: 42.0_f32.to_radians(),
            },
            CameraMode::WingtipCam => {
                let half_span = (spec.aero.wing_span_m * 0.52).max(3.5);
                let eye_ned = aircraft_pos_ned
                    + attitude.rotate_body_to_world(DVec3::new(-1.8, half_span, -0.4));
                let target_ned = aircraft_pos_ned
                    + attitude.rotate_body_to_world(DVec3::new(4.5, -1.0, 0.2));
                CameraPose {
                    eye_rebased_yup: rebase.to_render_yup(eye_ned),
                    target_rebased_yup: rebase.to_render_yup(target_ned),
                    up_yup: attitude.rotate_body_to_world(-DVec3::Z).ned_to_render_yup().normalized(),
                    fov_y_rad: 58.0_f32.to_radians(),
                }
            }
        }
    }
}
