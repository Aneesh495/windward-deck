//! Sectional vector chart & TAWS terrain-clearance overlay renderer building on offline_map.

use crate::corridor::{AirspaceClass, CorridorWorld};
use crate::offline_map::OfflineMapStyle;
use crate::terrain::SceneryWorld;
use serde::{Deserialize, Serialize};
use wd_math::DVec3;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChartWaypointOverlay {
    pub ident: String,
    pub north_m: f64,
    pub east_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChartRenderOptions {
    pub radius_m: f64,
    pub width_px: u32,
    pub height_px: u32,
    pub style: OfflineMapStyle,
    pub show_taws_clearance: bool,
    pub ownship_alt_msl_m: f64,
    pub show_airspace_rings: bool,
    pub route_waypoints: Vec<ChartWaypointOverlay>,
}

impl Default for ChartRenderOptions {
    fn default() -> Self {
        Self {
            radius_m: 12_000.0,
            width_px: 384,
            height_px: 384,
            style: OfflineMapStyle::SectionalHypsometric,
            show_taws_clearance: true,
            ownship_alt_msl_m: 1200.0,
            show_airspace_rings: true,
            route_waypoints: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SectionalChartOutput {
    pub width_px: u32,
    pub height_px: u32,
    pub min_terrain_m: f32,
    pub max_terrain_m: f32,
    pub taws_red_pixels: usize,
    pub taws_amber_pixels: usize,
    pub rgba: Vec<u8>,
}

/// Renders an enriched sectional chart with TAWS terrain threat coloring, airspace rings,
/// runway layout, and active flight-plan route polyline.
pub fn render_sectional_chart_rgba(
    world: &SceneryWorld,
    corridor: Option<&CorridorWorld>,
    center_ned: DVec3,
    ownship_ned: DVec3,
    ownship_hdg_deg: f64,
    track_history: &[DVec3],
    opts: &ChartRenderOptions,
) -> SectionalChartOutput {
    let w = opts.width_px.max(128);
    let h = opts.height_px.max(128);
    let mut rgba = vec![0u8; (w * h * 4) as usize];
    let mut min_elev = f32::MAX;
    let mut max_elev = f32::MIN;
    let mut taws_red = 0usize;
    let mut taws_amber = 0usize;

    let half_w = w as f64 * 0.5;
    let half_h = h as f64 * 0.5;
    let m_per_px = (2.0 * opts.radius_m) / (w.min(h) as f64);

    for py in 0..h {
        let dn = (half_h - py as f64) * m_per_px;
        let north = center_ned.x + dn;
        for px in 0..w {
            let de = (px as f64 - half_w) * m_per_px;
            let east = center_ned.y + de;

            let (elev, biome, _prep) = if let Some(c) = corridor {
                c.sample_corridor_elevation_and_biome(north, east)
            } else {
                let (e, b, p, _) = world.sample_elevation_and_biome(north, east);
                (e, b, p)
            };
            let ef = elev as f32;
            min_elev = min_elev.min(ef);
            max_elev = max_elev.max(ef);

            let mut rgb = biome.base_rgb();
            if opts.style == OfflineMapStyle::HighContrastNight {
                rgb = [rgb[0] * 0.40, rgb[1] * 0.48, rgb[2] * 0.62];
            }

            // TAWS warning shading relative to ownship altitude
            if opts.show_taws_clearance && elev > 1.0 {
                let clearance_m = opts.ownship_alt_msl_m - elev;
                if clearance_m < 30.0 {
                    // Within 100 ft or above ownship -> dotted TAWS red threat tint
                    if (px + py) % 3 == 0 {
                        rgb = [0.88, 0.14, 0.14];
                        taws_red += 1;
                    }
                } else if clearance_m < 304.8 {
                    // Within 1000 ft vertical -> amber caution tint
                    if (px + py * 2) % 4 == 0 {
                        rgb = [0.86, 0.62, 0.12];
                        taws_amber += 1;
                    }
                }
            }

            // 150m topographic contour band + 5 km range graticule
            let contour = (elev / 150.0).fract().abs();
            if elev > 2.0 && (contour < 0.04 || contour > 0.96) {
                rgb = [rgb[0] * 0.72, rgb[1] * 0.72, rgb[2] * 0.72];
            }
            if north.rem_euclid(5000.0) < m_per_px * 1.1 || east.rem_euclid(5000.0) < m_per_px * 1.1 {
                rgb = [
                    (rgb[0] + 0.09).min(1.0),
                    (rgb[1] + 0.09).min(1.0),
                    (rgb[2] + 0.09).min(1.0),
                ];
            }

            let idx = ((py * w + px) * 4) as usize;
            rgba[idx] = (rgb[0].clamp(0.0, 1.0) * 255.0) as u8;
            rgba[idx + 1] = (rgb[1].clamp(0.0, 1.0) * 255.0) as u8;
            rgba[idx + 2] = (rgb[2].clamp(0.0, 1.0) * 255.0) as u8;
            rgba[idx + 3] = 255;
        }
    }

    let to_px = |n: f64, e: f64| -> (i32, i32) {
        let px = ((e - center_ned.y) / m_per_px + half_w).round() as i32;
        let py = (half_h - (n - center_ned.x) / m_per_px).round() as i32;
        (px, py)
    };

    // Draw Class B/C/D airspace circles if enabled
    if opts.show_airspace_rings {
        if let Some(c) = corridor {
            for vol in &c.airspaces {
                let col = match vol.class {
                    AirspaceClass::ClassB => [45, 130, 255, 220],
                    AirspaceClass::ClassC => [215, 70, 215, 220],
                    _ => [95, 175, 255, 220],
                };
                draw_circle_outline(
                    &mut rgba,
                    w,
                    h,
                    to_px(vol.center_north_m, vol.center_east_m),
                    (vol.radius_m / m_per_px).round() as i32,
                    col,
                );
            }
        } else {
            draw_circle_outline(&mut rgba, w, h, to_px(0.0, 0.0), (7400.0 / m_per_px).round() as i32, [95, 175, 255, 220]);
        }
    }

    // Draw runways
    for rwy in &world.airport.runways {
        let p0 = to_px(rwy.end_a.threshold_north_m, rwy.end_a.threshold_east_m);
        let p1 = to_px(rwy.end_b.threshold_north_m, rwy.end_b.threshold_east_m);
        draw_thick_line(&mut rgba, w, h, p0, p1, 2, [242, 242, 245, 255]);
    }

    // Draw planned route polyline + waypoint diamonds
    if opts.route_waypoints.len() >= 2 {
        for pair in opts.route_waypoints.windows(2) {
            let p0 = to_px(pair[0].north_m, pair[0].east_m);
            let p1 = to_px(pair[1].north_m, pair[1].east_m);
            draw_thick_line(&mut rgba, w, h, p0, p1, 1, [245, 70, 235, 255]);
        }
        for wp in &opts.route_waypoints {
            let (wx, wy) = to_px(wp.north_m, wp.east_m);
            draw_marker_square(&mut rgba, w, h, wx, wy, 3, [255, 165, 255, 255]);
        }
    }

    // Draw flown track polyline
    for pair in track_history.windows(2) {
        let p0 = to_px(pair[0].x, pair[0].y);
        let p1 = to_px(pair[1].x, pair[1].y);
        draw_thick_line(&mut rgba, w, h, p0, p1, 1, [85, 240, 255, 255]);
    }

    // Draw ownship vector triangle
    let (ax, ay) = to_px(ownship_ned.x, ownship_ned.y);
    let hdg_rad = ownship_hdg_deg.to_radians();
    let nx = (ax as f64 + hdg_rad.sin() * 10.0).round() as i32;
    let ny = (ay as f64 - hdg_rad.cos() * 10.0).round() as i32;
    draw_thick_line(&mut rgba, w, h, (ax, ay), (nx, ny), 1, [255, 225, 45, 255]);
    draw_marker_square(&mut rgba, w, h, ax, ay, 3, [255, 225, 45, 255]);

    SectionalChartOutput {
        width_px: w,
        height_px: h,
        min_terrain_m: min_elev,
        max_terrain_m: max_elev,
        taws_red_pixels: taws_red,
        taws_amber_pixels: taws_amber,
        rgba,
    }
}

fn draw_circle_outline(rgba: &mut [u8], w: u32, h: u32, center: (i32, i32), radius: i32, col: [u8; 4]) {
    if radius < 3 || radius > 2000 {
        return;
    }
    let steps = (radius * 4).clamp(36, 360);
    for i in 0..steps {
        let a = (i as f64 / steps as f64) * std::f64::consts::TAU;
        let x = center.0 + (a.cos() * radius as f64).round() as i32;
        let y = center.1 + (a.sin() * radius as f64).round() as i32;
        put_px(rgba, w, h, x, y, col);
    }
}

fn draw_marker_square(rgba: &mut [u8], w: u32, h: u32, cx: i32, cy: i32, r: i32, col: [u8; 4]) {
    for dy in -r..=r {
        for dx in -r..=r {
            put_px(rgba, w, h, cx + dx, cy + dy, col);
        }
    }
}

fn draw_thick_line(
    rgba: &mut [u8],
    w: u32,
    h: u32,
    p0: (i32, i32),
    p1: (i32, i32),
    half_thick: i32,
    col: [u8; 4],
) {
    let steps = (p1.0 - p0.0).abs().max((p1.1 - p0.1).abs()).max(1);
    for i in 0..=steps {
        let t = i as f64 / steps as f64;
        let x = (p0.0 as f64 + (p1.0 - p0.0) as f64 * t).round() as i32;
        let y = (p0.1 as f64 + (p1.1 - p0.1) as f64 * t).round() as i32;
        for dy in -half_thick..=half_thick {
            for dx in -half_thick..=half_thick {
                put_px(rgba, w, h, x + dx, y + dy, col);
            }
        }
    }
}

#[inline]
fn put_px(rgba: &mut [u8], w: u32, h: u32, x: i32, y: i32, col: [u8; 4]) {
    if x >= 0 && y >= 0 && x < w as i32 && y < h as i32 {
        let idx = ((y as u32 * w + x as u32) * 4) as usize;
        rgba[idx..idx + 4].copy_from_slice(&col);
    }
}
