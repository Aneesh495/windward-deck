//! Low-resource offline elevation/vector map data and RGBA rasterizer for MFD & CLI export.

use crate::terrain::SceneryWorld;
use serde::{Deserialize, Serialize};
use wd_math::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OfflineMapStyle {
    SectionalHypsometric,
    HighContrastNight,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OfflineMapData {
    pub icao: String,
    pub radius_m: f64,
    pub width_px: u32,
    pub height_px: u32,
    pub min_elev_m: f32,
    pub max_elev_m: f32,
    pub center_north_m: f64,
    pub center_east_m: f64,
}

/// Renders a low-resource offline terrain elevation + runway + track map into an RGBA8 buffer.
pub fn render_offline_map_rgba(
    world: &SceneryWorld,
    center_ned: DVec3,
    aircraft_ned: DVec3,
    aircraft_heading_deg: f64,
    track_history_ned: &[DVec3],
    radius_m: f64,
    width_px: u32,
    height_px: u32,
    style: OfflineMapStyle,
) -> (OfflineMapData, Vec<u8>) {
    let w = width_px.max(64);
    let h = height_px.max(64);
    let mut rgba = vec![0u8; (w * h * 4) as usize];
    let mut min_elev = f32::MAX;
    let mut max_elev = f32::MIN;

    let half_w = w as f64 * 0.5;
    let half_h = h as f64 * 0.5;
    let scale_m_per_px = (2.0 * radius_m) / (w.min(h) as f64);

    // Pass 1: elevation & biome + topographic contour lines
    for py in 0..h {
        let dn = (half_h - py as f64) * scale_m_per_px;
        let north = center_ned.x + dn;
        for px in 0..w {
            let de = (px as f64 - half_w) * scale_m_per_px;
            let east = center_ned.y + de;
            let (elev, biome, _, _) = world.sample_elevation_and_biome(north, east);
            let ef = elev as f32;
            if ef < min_elev {
                min_elev = ef;
            }
            if ef > max_elev {
                max_elev = ef;
            }

            let mut rgb = biome.base_rgb();
            if style == OfflineMapStyle::HighContrastNight {
                rgb = [rgb[0] * 0.45, rgb[1] * 0.52, rgb[2] * 0.65];
            }
            // Subtle 100 m topographic contour bands
            let contour = (elev / 100.0).fract().abs();
            if elev > 1.0 && (contour < 0.04 || contour > 0.96) {
                rgb = [rgb[0] * 0.72, rgb[1] * 0.72, rgb[2] * 0.72];
            }
            // Grid lines every 2 km
            if ((north.rem_euclid(2000.0)) < scale_m_per_px * 1.1)
                || ((east.rem_euclid(2000.0)) < scale_m_per_px * 1.1)
            {
                rgb = [
                    (rgb[0] + 0.08).min(1.0),
                    (rgb[1] + 0.08).min(1.0),
                    (rgb[2] + 0.08).min(1.0),
                ];
            }

            let idx = ((py * w + px) * 4) as usize;
            rgba[idx] = (rgb[0].clamp(0.0, 1.0) * 255.0) as u8;
            rgba[idx + 1] = (rgb[1].clamp(0.0, 1.0) * 255.0) as u8;
            rgba[idx + 2] = (rgb[2].clamp(0.0, 1.0) * 255.0) as u8;
            rgba[idx + 3] = 255;
        }
    }

    let to_px = |ned: DVec3| -> (i32, i32) {
        let px = (half_w + (ned.y - center_ned.y) / scale_m_per_px).round() as i32;
        let py = (half_h - (ned.x - center_ned.x) / scale_m_per_px).round() as i32;
        (px, py)
    };

    // Pass 2: Draw runways prominently
    for rwy in &world.airport.runways {
        let a = DVec3::new(rwy.end_a.threshold_north_m, rwy.end_a.threshold_east_m, 0.0);
        let b = DVec3::new(rwy.end_b.threshold_north_m, rwy.end_b.threshold_east_m, 0.0);
        let (ax, ay) = to_px(a);
        let (bx, by) = to_px(b);
        draw_thick_line(&mut rgba, w, h, ax, ay, bx, by, 2, [245, 245, 245, 255]);
    }

    // Pass 3: Draw flight path history
    for pair in track_history_ned.windows(2) {
        let (x0, y0) = to_px(pair[0]);
        let (x1, y1) = to_px(pair[1]);
        draw_thick_line(&mut rgba, w, h, x0, y0, x1, y1, 1, [60, 230, 255, 255]);
    }

    // Pass 4: Draw aircraft marker triangle
    let (cx, cy) = to_px(aircraft_ned);
    let hdg_rad = aircraft_heading_deg.to_radians();
    let tip_x = cx + (hdg_rad.sin() * 8.0).round() as i32;
    let tip_y = cy - (hdg_rad.cos() * 8.0).round() as i32;
    draw_thick_line(&mut rgba, w, h, cx, cy, tip_x, tip_y, 2, [255, 210, 40, 255]);
    draw_disk(&mut rgba, w, h, cx, cy, 3, [255, 95, 45, 255]);

    (
        OfflineMapData {
            icao: world.airport.icao.clone(),
            radius_m,
            width_px: w,
            height_px: h,
            min_elev_m: min_elev,
            max_elev_m: max_elev,
            center_north_m: center_ned.x,
            center_east_m: center_ned.y,
        },
        rgba,
    )
}

fn put_px(rgba: &mut [u8], w: u32, h: u32, x: i32, y: i32, color: [u8; 4]) {
    if x >= 0 && y >= 0 && (x as u32) < w && (y as u32) < h {
        let idx = ((y as u32 * w + x as u32) * 4) as usize;
        rgba[idx..idx + 4].copy_from_slice(&color);
    }
}

fn draw_disk(rgba: &mut [u8], w: u32, h: u32, cx: i32, cy: i32, r: i32, color: [u8; 4]) {
    for dy in -r..=r {
        for dx in -r..=r {
            if dx * dx + dy * dy <= r * r {
                put_px(rgba, w, h, cx + dx, cy + dy, color);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_thick_line(
    rgba: &mut [u8],
    w: u32,
    h: u32,
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    radius: i32,
    color: [u8; 4],
) {
    let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let x = (x0 as f32 + (x1 - x0) as f32 * t).round() as i32;
        let y = (y0 as f32 + (y1 - y0) as f32 * t).round() as i32;
        draw_disk(rgba, w, h, x, y, radius, color);
    }
}
