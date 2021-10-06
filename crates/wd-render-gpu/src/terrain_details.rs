//! Procedural 3D terminal concourses, control tower cabs, hangars with bay doors,
//! highway bridge spans, and obstruction radio towers / wind turbines.

use crate::scene::{push_box_to, GpuVertex};
use wd_math::Vec3;
use wd_scenery::{RegionId, SceneryWorld};

pub fn append_terminal_architecture_and_hazards(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    world: &SceneryWorld,
    rebase_n: f32,
    rebase_e: f32,
) {
    let ap = &world.airport;
    let tower_x = ap.tower_ned_m.y as f32 - rebase_e;
    let tower_z = -(ap.tower_ned_m.x as f32 - rebase_n);
    let tower_ground = world.elevation_at(ap.tower_ned_m.x, ap.tower_ned_m.y) as f32;

    // 1. Airport passenger / FBO terminal concourse near apron
    if let Some(stand) = ap.parking_stands.first() {
        let tx = stand.east_m as f32 - rebase_e + 22.0;
        let tz = -(stand.north_m as f32 - rebase_n) - 34.0;
        let ty = stand.elevation_m as f32;
        if !ap.runways.iter().any(|r| r.contains_point(stand.north_m + 34.0, stand.east_m + 22.0, 32.0)) {
            // Main concourse concrete base + tinted upper glass gallery
            push_box_to(
                verts,
                inds,
                Vec3::new(tx, ty + 3.2, tz),
                Vec3::new(18.0, 3.2, 8.5),
                [0.78, 0.79, 0.82, 1.0],
                [0.1, 0.7, 0.0, 1.0],
            );
            push_box_to(
                verts,
                inds,
                Vec3::new(tx, ty + 7.2, tz),
                Vec3::new(16.5, 1.2, 7.8),
                [0.18, 0.42, 0.58, 1.0],
                [0.6, 0.15, 0.08, 1.0],
            );
        }
    }

    // 2. Control tower shaft & angled glass cab (if clear of runways)
    if !ap.runways.iter().any(|r| r.contains_point(ap.tower_ned_m.x, ap.tower_ned_m.y, 24.0)) {
        let cab_base_y = tower_ground + 22.0;
        push_box_to(
            verts,
            inds,
            Vec3::new(tower_x, tower_ground + 11.0, tower_z),
            Vec3::new(2.2, 11.0, 2.2),
            [0.82, 0.82, 0.85, 1.0],
            [0.1, 0.7, 0.0, 1.0],
        );
        push_box_to(
            verts,
            inds,
            Vec3::new(tower_x, cab_base_y + 2.0, tower_z),
            Vec3::new(3.8, 2.0, 3.8),
            [0.15, 0.35, 0.46, 1.0],
            [0.7, 0.15, 0.08, 1.0],
        );
        push_box_to(
            verts,
            inds,
            Vec3::new(tower_x, cab_base_y + 4.4, tower_z),
            Vec3::new(4.2, 0.4, 4.2),
            [0.28, 0.30, 0.34, 1.0],
            [0.3, 0.5, 0.0, 1.0],
        );
    }

    // 3. Regional charted obstruction radio masts (red/white alternating segments) clear of runway corridor
    let mast_offsets = match ap.region {
        RegionId::PacificNorthwest | RegionId::SanFranciscoBay => [(4800.0, 3200.0, 88.0), (-5200.0, 4100.0, 105.0)],
        RegionId::RockyMountainAlpine => [(5600.0, -3400.0, 62.0), (-4900.0, -4500.0, 74.0)],
        _ => [(4200.0, 2900.0, 72.0), (-4600.0, 3600.0, 80.0)],
    };
    for (mn, me, mh) in mast_offsets {
        if ap.runways.iter().any(|r| r.contains_point(mn, me, 250.0)) {
            continue;
        }
        let h_gnd = world.elevation_at(mn, me) as f32;
        if h_gnd <= 1.0 {
            continue;
        }
        let mx = me as f32 - rebase_e;
        let mz = -(mn as f32 - rebase_n);
        let segs = 4;
        let seg_h = (mh as f32) / segs as f32;
        for s in 0..segs {
            let sy = h_gnd + (s as f32 + 0.5) * seg_h;
            let col = if s % 2 == 0 {
                [0.94, 0.16, 0.12, 1.0]
            } else {
                [0.96, 0.96, 0.96, 1.0]
            };
            push_box_to(
                verts,
                inds,
                Vec3::new(mx, sy, mz),
                Vec3::new(1.1, seg_h * 0.5, 1.1),
                col,
                [0.3, 0.4, 0.0, 1.0],
            );
        }
        // Top obstruction red strobe lamp
        push_box_to(
            verts,
            inds,
            Vec3::new(mx, h_gnd + mh as f32 + 1.2, mz),
            Vec3::new(1.3, 1.2, 1.3),
            [1.0, 0.12, 0.08, 1.0],
            [0.0, 0.2, 0.98, 0.0],
        );
    }
}
