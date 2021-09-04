//! 3D runway edge/threshold lighting, physical PAPI light housings, ALS rabbit bars,
//! heliport perimeter beacons, and celestial night stars.

use crate::scene::{push_box_to, GpuVertex};
use wd_math::Vec3;
use wd_scenery::{PapiIndication, SceneryWorld, SkyLightingState};

pub fn append_airport_lighting_and_sky_stars(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    world: &SceneryWorld,
    rebase_n: f32,
    rebase_e: f32,
    lighting: &SkyLightingState,
    papi: Option<PapiIndication>,
    sim_time_s: f64,
    ac_yup: Vec3,
) {
    let rwy = world.airport.primary_runway();
    let elev = rwy.elevation_m as f32;
    let hdg = rwy.end_a.heading_true_deg.to_radians();
    let dn = hdg.cos() as f32;
    let de = hdg.sin() as f32;
    let rn = -de;
    let re = dn;

    let a_x = rwy.end_a.threshold_east_m as f32 - rebase_e;
    let a_z = -(rwy.end_a.threshold_north_m as f32 - rebase_n);
    let len = rwy.length_m as f32;
    let half_w = (rwy.width_m as f32 * 0.5) + 1.8;

    let fx = de;
    let fz = -dn;
    let rx = re;
    let rz = -rn;

    let light_emissive = if lighting.runway_lights_on { 0.96 } else { 0.18 };

    // Runway edge lights spaced every 90m; final 600m caution zone amber
    let steps = (len / 90.0).floor() as i32;
    for i in 0..=steps {
        let along = (i as f32) * 90.0;
        let caution_zone = along > (len - 600.0);
        let col = if caution_zone {
            [0.98, 0.72, 0.12, 1.0]
        } else {
            [0.96, 0.97, 1.0, 1.0]
        };
        for side in [-1.0_f32, 1.0_f32] {
            let lx = a_x + fx * along + rx * (side * half_w);
            let lz = a_z + fz * along + rz * (side * half_w);
            push_box_to(
                verts,
                inds,
                Vec3::new(lx, elev + 0.35, lz),
                Vec3::new(0.24, 0.35, 0.24),
                col,
                [0.0, 0.2, light_emissive, 0.0],
            );
        }
    }

    // Threshold green / runway-end red bars
    for j in -3..=3 {
        let lat = (j as f32) * (half_w * 0.26);
        push_box_to(
            verts,
            inds,
            Vec3::new(a_x + rx * lat, elev + 0.30, a_z + rz * lat),
            Vec3::new(0.26, 0.25, 0.26),
            [0.14, 0.95, 0.30, 1.0],
            [0.0, 0.2, light_emissive, 0.0],
        );
        let end_x = a_x + fx * len + rx * lat;
        let end_z = a_z + fz * len + rz * lat;
        push_box_to(
            verts,
            inds,
            Vec3::new(end_x, elev + 0.30, end_z),
            Vec3::new(0.26, 0.25, 0.26),
            [0.98, 0.16, 0.14, 1.0],
            [0.0, 0.2, light_emissive, 0.0],
        );
    }

    // Physical 4-unit PAPI array on left side 300m beyond threshold
    let white_count = match papi.unwrap_or(PapiIndication::OnGlideTwoWhiteTwoRed) {
        PapiIndication::TooHighFourWhite => 4,
        PapiIndication::SlightlyHighThreeWhiteOneRed => 3,
        PapiIndication::OnGlideTwoWhiteTwoRed => 2,
        PapiIndication::SlightlyLowOneWhiteThreeRed => 1,
        PapiIndication::TooLowFourRed => 0,
    };
    for idx in 0..4 {
        let lat = -(half_w + 11.0 + idx as f32 * 4.5);
        let px = a_x + fx * 300.0 + rx * lat;
        let pz = a_z + fz * 300.0 + rz * lat;
        let is_white = idx < white_count;
        let col = if is_white {
            [0.98, 0.98, 0.98, 1.0]
        } else {
            [0.98, 0.14, 0.12, 1.0]
        };
        push_box_to(
            verts,
            inds,
            Vec3::new(px, elev + 0.85, pz),
            Vec3::new(0.65, 0.45, 0.45),
            col,
            [0.0, 0.15, 0.95, 0.0],
        );
    }

    // Sequenced Approach Lighting System (ALS) rabbit flasher ahead of threshold
    if rwy.end_a.has_approach_lights {
        let pulse_idx = ((sim_time_s * 6.0) as i32).rem_euclid(6);
        for k in 0..6 {
            let d_before = 90.0 + (k as f32) * 85.0;
            let px = a_x - fx * d_before;
            let pz = a_z - fz * d_before;
            let flash = if k == pulse_idx { 1.0 } else { 0.35 };
            push_box_to(
                verts,
                inds,
                Vec3::new(px, elev + 0.55, pz),
                Vec3::new(0.45, 0.35, 0.45),
                [0.96, 0.96, 1.0, 1.0],
                [0.0, 0.2, light_emissive * flash, 0.0],
            );
        }
    }

    // Heliport perimeter green pad lights
    for pad in &world.airport.helipads {
        let hx = pad.east_m as f32 - rebase_e;
        let hz = -(pad.north_m as f32 - rebase_n);
        let py = pad.elevation_m as f32;
        let rad = (pad.radius_m as f32) + 1.0;
        for step in 0..8 {
            let a = (step as f32 / 8.0) * std::f32::consts::TAU;
            push_box_to(
                verts,
                inds,
                Vec3::new(hx + a.cos() * rad, py + 0.25, hz + a.sin() * rad),
                Vec3::new(0.25, 0.22, 0.25),
                [0.18, 0.96, 0.42, 1.0],
                [0.0, 0.2, light_emissive, 0.0],
            );
        }
    }

    // Twilight / Night starfield dome centered around ownship
    if lighting.sun_elevation_deg < 4.0 {
        let star_bright = ((4.0 - lighting.sun_elevation_deg) / 10.0).clamp(0.0, 0.95);
        for s_idx in 0..36 {
            let az = (s_idx as f32) * 0.618_034 * std::f32::consts::TAU;
            let el = 0.18 + ((s_idx * 17) % 10) as f32 * 0.065;
            let r = 14_000.0;
            let sx = ac_yup.x + r * el.cos() * az.sin();
            let sy = ac_yup.y + r * el.sin();
            let sz = ac_yup.z - r * el.cos() * az.cos();
            push_box_to(
                verts,
                inds,
                Vec3::new(sx, sy, sz),
                Vec3::new(26.0, 26.0, 26.0),
                [0.95, 0.96, 1.0, 1.0],
                [0.0, 0.1, star_bright, 0.0],
            );
        }
    }
}
