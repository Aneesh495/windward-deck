//! Wet precipitation streaks, rotor downwash dust rings, and high-G wingtip vortex trails for `wd-render-gpu`.

use crate::scene::{push_box_to, GpuVertex};
use wd_math::Vec3;
use wd_scenery::SkyLightingState;
use wd_sim::RigidBodyState;

pub fn append_weather_and_wake_effects_3d(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    ac_yup: Vec3,
    ground_y: f32,
    wing_span_m: f32,
    state: &RigidBodyState,
    lighting: &SkyLightingState,
    is_rotorcraft: bool,
) {
    // 1. Falling directional rain streaks when precipitation active
    if lighting.rain_intensity > 0.15 {
        let count = (lighting.rain_intensity * 36.0) as i32;
        let phase = (state.sim_time_s * 18.0) as f32;
        for i in 0..count {
            let fi = i as f32;
            let dx = ((fi * 7.31).sin()) * 28.0;
            let dz = ((fi * 11.17).cos()) * 28.0;
            let dy = 14.0 - ((phase + fi * 3.7) % 24.0);
            push_box_to(
                verts,
                inds,
                ac_yup + Vec3::new(dx, dy, dz),
                Vec3::new(0.03, 0.55, 0.03),
                [0.72, 0.82, 0.94, 0.45],
                [0.0, 0.2, 0.2, 0.0],
            );
        }
    }

    // 2. Rotorcraft ground-effect dust/wash ring when hovering near unpaved or dry earth (< 18 m AGL)
    let agl = (ac_yup.y - ground_y).max(0.0);
    if is_rotorcraft && agl < 18.0 && state.rotor_rpm > 120.0 {
        let ring_r = 4.5 + (agl * 0.45);
        for seg in 0..12 {
            let a = (seg as f32 / 12.0) * std::f32::consts::TAU + (state.sim_time_s as f32 * 2.2);
            let px = ac_yup.x + a.cos() * ring_r;
            let pz = ac_yup.z + a.sin() * ring_r;
            push_box_to(
                verts,
                inds,
                Vec3::new(px, ground_y + 0.35, pz),
                Vec3::new(0.85, 0.28, 0.85),
                [0.62, 0.58, 0.50, 0.35],
                [0.0, 0.95, 0.0, 0.0],
            );
        }
    }

    // 3. Wingtip vortex ribbons at high airspeed (> 55 m/s)
    let spd = state.vel_ned_mps.length() as f32;
    if !is_rotorcraft && spd > 55.0 {
        let half = wing_span_m * 0.5;
        let trail_vec = -Vec3::new(
            state.vel_ned_mps.y as f32,
            (-state.vel_ned_mps.z) as f32,
            (-state.vel_ned_mps.x) as f32,
        )
        .normalized();
        for side in [-1.0_f32, 1.0_f32] {
            let tip = ac_yup + Vec3::new(side * half, 0.1, 0.0) + trail_vec * 6.0;
            push_box_to(
                verts,
                inds,
                tip,
                Vec3::new(0.06, 0.06, 4.5),
                [0.90, 0.94, 0.98, 0.30],
                [0.0, 0.5, 0.15, 0.0],
            );
        }
    }
}
