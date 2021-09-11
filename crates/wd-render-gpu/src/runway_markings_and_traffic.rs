//! Detailed 3D runway surface markings (piano keys, touchdown zone bars, centerline),
//! taxiway yellow leadlines, helipad H/circle pads, and live 3D AI pattern traffic silhouettes.

use crate::scene::{push_box_to, GpuVertex};
use wd_atc::TrafficAircraft;
use wd_math::{Mat4, Vec3};
use wd_scenery::{AirportSpec, SceneryWorld, TaxiNetwork};

pub fn append_runway_markings_and_taxi_lines(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    world: &SceneryWorld,
    rebase_n: f32,
    rebase_e: f32,
) {
    let ap: &AirportSpec = &world.airport;
    let rwy = ap.primary_runway();
    let elev = rwy.elevation_m as f32 + 0.06;
    let hdg = rwy.end_a.heading_true_deg.to_radians();
    let dn = hdg.cos() as f32;
    let de = hdg.sin() as f32;
    let rn = -de;
    let re = dn;

    let fx = de;
    let fz = -dn;
    let rx = re;
    let rz = -rn;

    let a_x = rwy.end_a.threshold_east_m as f32 - rebase_e;
    let a_z = -(rwy.end_a.threshold_north_m as f32 - rebase_n);
    let len = rwy.length_m as f32;
    let half_w = rwy.width_m as f32 * 0.5;
    let paint_mat = [0.0, 0.85, 0.04, 1.0];
    let white = [0.94, 0.94, 0.95, 1.0];
    let yellow = [0.95, 0.78, 0.14, 1.0];

    // 1. Threshold piano-key stripes on both ends
    for end_along in [18.0_f32, len - 48.0] {
        for stripe in -4..=4 {
            if stripe == 0 {
                continue;
            }
            let lat = (stripe as f32) * (half_w * 0.19);
            let cx = a_x + fx * (end_along + 15.0) + rx * lat;
            let cz = a_z + fz * (end_along + 15.0) + rz * lat;
            push_flat_oriented_patch(
                verts,
                inds,
                Vec3::new(cx, elev, cz),
                Vec3::new(fx, 0.0, fz),
                Vec3::new(rx, 0.0, rz),
                14.0,
                0.85,
                white,
                paint_mat,
            );
        }
    }

    // 2. Fixed distance / aiming point blocks (300m from threshold) & TDZ bars (150m, 450m)
    for &aim in &[300.0_f32, len - 300.0] {
        for side in [-1.0_f32, 1.0_f32] {
            let lat = side * (half_w * 0.42);
            let cx = a_x + fx * aim + rx * lat;
            let cz = a_z + fz * aim + rz * lat;
            push_flat_oriented_patch(
                verts,
                inds,
                Vec3::new(cx, elev, cz),
                Vec3::new(fx, 0.0, fz),
                Vec3::new(rx, 0.0, rz),
                22.0,
                3.2,
                white,
                paint_mat,
            );
        }
    }

    // 3. Centerline dashed white stripes along runway
    let dash_count = (len / 60.0).floor() as i32;
    for d in 1..dash_count {
        let along = (d as f32) * 60.0;
        let cx = a_x + fx * along;
        let cz = a_z + fz * along;
        push_flat_oriented_patch(
            verts,
            inds,
            Vec3::new(cx, elev, cz),
            Vec3::new(fx, 0.0, fz),
            Vec3::new(rx, 0.0, rz),
            16.0,
            0.55,
            white,
            paint_mat,
        );
    }

    // 4. Airport taxiway centerline markings from Dijkstra TaxiNetwork
    let taxi = TaxiNetwork::build_for_airport(ap);
    for edge in &taxi.edges {
        if edge.from_id < edge.to_id {
            if let (Some(n0), Some(n1)) = (
                taxi.nodes.iter().find(|n| n.id == edge.from_id),
                taxi.nodes.iter().find(|n| n.id == edge.to_id),
            ) {
                let p0 = Vec3::new(n0.east_m as f32 - rebase_e, elev, -(n0.north_m as f32 - rebase_n));
                let p1 = Vec3::new(n1.east_m as f32 - rebase_e, elev, -(n1.north_m as f32 - rebase_n));
                let dvec = p1 - p0;
                let seg_len = dvec.length();
                if seg_len > 2.0 {
                    let fdir = dvec / seg_len;
                    let rdir = Vec3::new(-fdir.z, 0.0, fdir.x);
                    push_flat_oriented_patch(
                        verts,
                        inds,
                        (p0 + p1) * 0.5,
                        fdir,
                        rdir,
                        seg_len * 0.48,
                        0.45,
                        yellow,
                        paint_mat,
                    );
                }
            }
        }
    }

    // 5. Helipad painted H markings
    for pad in &ap.helipads {
        let hx = pad.east_m as f32 - rebase_e;
        let hz = -(pad.north_m as f32 - rebase_n);
        let py = pad.elevation_m as f32 + 0.07;
        push_box_to(verts, inds, Vec3::new(hx - 2.6, py, hz), Vec3::new(0.45, 0.04, 4.2), yellow, paint_mat);
        push_box_to(verts, inds, Vec3::new(hx + 2.6, py, hz), Vec3::new(0.45, 0.04, 4.2), yellow, paint_mat);
        push_box_to(verts, inds, Vec3::new(hx, py, hz), Vec3::new(2.6, 0.04, 0.55), yellow, paint_mat);
    }
}

/// Renders AI closed-circuit pattern traffic aircraft as crisp 3D silhouettes with wingtip nav strobes.
pub fn append_ai_traffic_aircraft(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    traffic: &[TrafficAircraft],
    rebase_n: f32,
    rebase_e: f32,
) {
    for ac in traffic {
        let px = ac.pos_ned_m.y as f32 - rebase_e;
        let py = (-ac.pos_ned_m.z) as f32;
        let pz = -(ac.pos_ned_m.x as f32 - rebase_n);
        let yaw_rad = ac.heading_deg.to_radians() as f32;
        let rot = Mat4::from_rotation_y(-yaw_rad);
        let ctr = Vec3::new(px, py, pz);

        // Fuselage + Wing + Tail simplified 3D frame
        let xf = Mat4::from_translation(ctr) * rot;
        let wing_l = xf.transform_point(Vec3::new(-5.4, 0.1, 0.0));
        let wing_r = xf.transform_point(Vec3::new(5.4, 0.1, 0.0));

        push_box_to(verts, inds, ctr, Vec3::new(1.2, 0.9, 4.2), [0.92, 0.94, 0.96, 1.0], [0.25, 0.45, 0.0, 1.0]);
        push_box_to(verts, inds, ctr + Vec3::new(0.0, 0.2, 0.0), Vec3::new(5.2, 0.22, 1.1), [0.85, 0.22, 0.18, 1.0], [0.2, 0.5, 0.0, 1.0]);
        // Red left nav / green right nav lights
        push_box_to(verts, inds, wing_l, Vec3::new(0.32, 0.32, 0.32), [0.98, 0.14, 0.12, 1.0], [0.0, 0.2, 0.95, 0.0]);
        push_box_to(verts, inds, wing_r, Vec3::new(0.32, 0.32, 0.32), [0.14, 0.96, 0.28, 1.0], [0.0, 0.2, 0.95, 0.0]);
    }
}

#[allow(clippy::too_many_arguments)]
fn push_flat_oriented_patch(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    center: Vec3,
    fwd: Vec3,
    right: Vec3,
    half_len: f32,
    half_w: f32,
    color: [f32; 4],
    mat: [f32; 4],
) {
    let p0 = center - fwd * half_len - right * half_w;
    let p1 = center - fwd * half_len + right * half_w;
    let p2 = center + fwd * half_len + right * half_w;
    let p3 = center + fwd * half_len - right * half_w;
    let base = verts.len() as u32;
    let n = [0.0, 1.0, 0.0];
    for p in [p0, p1, p2, p3] {
        verts.push(GpuVertex {
            position: p.to_array(),
            normal: n,
            color,
            mat_params: mat,
        });
    }
    inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
}
