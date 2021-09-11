//! 3D animated cockpit interior geometry (panel, yoke/cyclic, levers, rudder pedals, gauges).

use crate::scene::GpuVertex;
use wd_aircraft::CockpitPanelSpec;
use wd_math::{Mat4, Vec3};
use wd_sim::{ControlInputs, RigidBodyState};

pub fn append_cockpit_3d(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    panel: &CockpitPanelSpec,
    ac_model: Mat4,
    inputs: &ControlInputs,
    state: &RigidBodyState,
    is_rotorcraft: bool,
) {
    // Structural glareshield & canopy frame posts
    for seg in &panel.structural_posts {
        let wp = ac_model.transform_point(seg.center);
        append_oriented_box(
            verts,
            inds,
            ac_model,
            seg.center,
            seg.half_extents,
            seg.color,
            [0.14, 0.65, 0.0, 0.0],
        );
        let _ = wp;
    }

    // Main instrument panel board
    append_oriented_box(
        verts,
        inds,
        ac_model,
        Vec3::new(0.0, -0.28, -0.58),
        Vec3::new(0.56, 0.16, 0.03),
        panel.panel_color,
        [0.18, 0.58, 0.0, 0.0],
    );

    // Illuminated gauge bezels across the 3D panel
    let gauge_count = panel.gauges.len().min(6);
    for i in 0..gauge_count {
        let gx = -0.36 + i as f32 * 0.14;
        let gy = -0.24 - ((i % 2) as f32 * 0.11);
        append_oriented_box(
            verts,
            inds,
            ac_model,
            Vec3::new(gx, gy, -0.545),
            Vec3::new(0.048, 0.048, 0.012),
            [0.08, 0.12, 0.16, 1.0],
            [0.2, 0.3, 0.18, 0.0],
        );
    }

    // Animated Control Stick / Yoke / Cyclic responding to live pilot inputs
    let stick_pivot = panel.control_stick_origin;
    let stick_mat = ac_model
        * Mat4::from_translation(stick_pivot)
        * Mat4::from_rotation_x((-inputs.elevator as f32) * 0.25)
        * Mat4::from_rotation_z((-inputs.aileron as f32) * 0.32)
        * Mat4::from_translation(-stick_pivot);

    append_oriented_box(
        verts,
        inds,
        stick_mat,
        stick_pivot + Vec3::new(0.0, 0.14, 0.0),
        Vec3::new(0.018, 0.14, 0.018),
        [0.16, 0.17, 0.19, 1.0],
        [0.5, 0.4, 0.0, 0.0],
    );
    if !is_rotorcraft {
        // Yoke crossbar
        append_oriented_box(
            verts,
            inds,
            stick_mat,
            stick_pivot + Vec3::new(0.0, 0.27, 0.02),
            Vec3::new(0.11, 0.022, 0.018),
            [0.12, 0.13, 0.15, 1.0],
            [0.3, 0.5, 0.0, 0.0],
        );
    }

    // Throttle / Collective lever
    let lever_val = if is_rotorcraft {
        inputs.collective as f32
    } else {
        inputs.throttle.clamp(0.0, 1.0) as f32
    };
    let lever_pos = Vec3::new(0.14, -0.36 + lever_val * 0.08, -0.44 - lever_val * 0.06);
    append_oriented_box(
        verts,
        inds,
        ac_model,
        lever_pos,
        Vec3::new(0.022, 0.022, 0.04),
        [0.82, 0.18, 0.16, 1.0],
        [0.2, 0.4, 0.05, 0.0],
    );

    // Flaps indicator tab
    append_oriented_box(
        verts,
        inds,
        ac_model,
        Vec3::new(0.24, -0.34 - (state.flaps_actual as f32) * 0.05, -0.48),
        Vec3::new(0.015, 0.015, 0.02),
        [0.92, 0.92, 0.94, 1.0],
        [0.2, 0.4, 0.1, 0.0],
    );

    crate::instruments_3d_overlay::append_cockpit_glass_avionics_3d(
        verts,
        inds,
        ac_model,
        state,
        false,
        state.bus_volts < 22.0 && state.bus_volts > 0.5,
    );
}

fn append_oriented_box(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    xf: Mat4,
    center: Vec3,
    h: Vec3,
    color: [f32; 4],
    mat: [f32; 4],
) {
    let faces = [
        (Vec3::X, [Vec3::new(h.x, -h.y, h.z), Vec3::new(h.x, -h.y, -h.z), Vec3::new(h.x, h.y, -h.z), Vec3::new(h.x, h.y, h.z)]),
        (-Vec3::X, [Vec3::new(-h.x, -h.y, -h.z), Vec3::new(-h.x, -h.y, h.z), Vec3::new(-h.x, h.y, h.z), Vec3::new(-h.x, h.y, -h.z)]),
        (Vec3::Y, [Vec3::new(-h.x, h.y, h.z), Vec3::new(h.x, h.y, h.z), Vec3::new(h.x, h.y, -h.z), Vec3::new(-h.x, h.y, -h.z)]),
        (-Vec3::Y, [Vec3::new(-h.x, -h.y, -h.z), Vec3::new(h.x, -h.y, -h.z), Vec3::new(h.x, -h.y, h.z), Vec3::new(-h.x, -h.y, h.z)]),
        (Vec3::Z, [Vec3::new(-h.x, -h.y, h.z), Vec3::new(h.x, -h.y, h.z), Vec3::new(h.x, h.y, h.z), Vec3::new(-h.x, h.y, h.z)]),
        (-Vec3::Z, [Vec3::new(h.x, -h.y, -h.z), Vec3::new(-h.x, -h.y, -h.z), Vec3::new(-h.x, h.y, -h.z), Vec3::new(h.x, h.y, -h.z)]),
    ];
    for (n, q) in faces {
        let base = verts.len() as u32;
        let wn = (xf
            .mul_vec4(wd_math::Vec4::new(n.x, n.y, n.z, 0.0))
            .xyz())
        .normalized()
        .to_array();
        for p in q {
            let wp = xf.transform_point(center + p);
            verts.push(GpuVertex {
                position: wp.to_array(),
                normal: wn,
                color,
                mat_params: mat,
            });
        }
        inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
}
