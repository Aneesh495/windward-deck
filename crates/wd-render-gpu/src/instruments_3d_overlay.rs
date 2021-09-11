//! 3D illuminated MFD/PFD glass displays, attitude indicator card, and annunciator warning lamps.

use crate::scene::{push_box_to, GpuVertex};
use wd_math::{Mat4, Vec3};
use wd_sim::RigidBodyState;

pub fn append_cockpit_glass_avionics_3d(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    ac_model: Mat4,
    state: &RigidBodyState,
    master_warn_lit: bool,
    master_caution_lit: bool,
) {
    // Central G1000-style PFD & MFD recessed glass screens
    for (idx, center_x) in [-0.22_f32, 0.20_f32].into_iter().enumerate() {
        let p = ac_model.transform_point(Vec3::new(center_x, -0.26, -0.55));
        push_box_to(
            verts,
            inds,
            p,
            Vec3::new(0.16, 0.11, 0.008),
            if idx == 0 {
                [0.10, 0.28, 0.48, 1.0]
            } else {
                [0.08, 0.22, 0.16, 1.0]
            },
            [0.05, 0.15, 0.55, 0.0],
        );
    }

    // Artificial horizon pitch/roll indicator strip on left PFD glass
    let euler = state.attitude.to_euler();
    let pfd_rot = ac_model
        * Mat4::from_translation(Vec3::new(-0.22, -0.26, -0.535))
        * Mat4::from_rotation_z(-(euler.roll as f32));
    let pitch_shift = (euler.pitch as f32 * 0.08).clamp(-0.06, 0.06);
    let hor_center = pfd_rot.transform_point(Vec3::new(0.0, -pitch_shift, 0.0));
    push_box_to(
        verts,
        inds,
        hor_center,
        Vec3::new(0.09, 0.006, 0.004),
        [0.95, 0.95, 0.32, 1.0],
        [0.0, 0.2, 0.90, 0.0],
    );

    // Master Warning (Red) & Master Caution (Amber) glareshield push-lamps
    let warn_pos = ac_model.transform_point(Vec3::new(-0.08, -0.11, -0.54));
    let warn_col = if master_warn_lit {
        [0.98, 0.14, 0.12, 1.0]
    } else {
        [0.32, 0.08, 0.08, 1.0]
    };
    push_box_to(
        verts,
        inds,
        warn_pos,
        Vec3::new(0.024, 0.014, 0.008),
        warn_col,
        [0.0, 0.2, if master_warn_lit { 0.95 } else { 0.1 }, 0.0],
    );

    let caut_pos = ac_model.transform_point(Vec3::new(-0.02, -0.11, -0.54));
    let caut_col = if master_caution_lit {
        [0.98, 0.72, 0.12, 1.0]
    } else {
        [0.32, 0.22, 0.06, 1.0]
    };
    push_box_to(
        verts,
        inds,
        caut_pos,
        Vec3::new(0.024, 0.014, 0.008),
        caut_col,
        [0.0, 0.2, if master_caution_lit { 0.95 } else { 0.1 }, 0.0],
    );
}
