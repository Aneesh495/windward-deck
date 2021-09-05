//! Extended 2D software HUD & cockpit tape rasterizer (compass tape, VSI bar, pitch ladder, slip ball).

use crate::font::{draw_line_2d, draw_rect, draw_text};
use wd_cockpit::{AccessibilitySettings, CameraMode, CockpitInstruments};

pub fn draw_extended_software_cockpit(
    rgba: &mut [u8],
    w: u32,
    h: u32,
    inst: &CockpitInstruments,
    a11y: &AccessibilitySettings,
    cam: CameraMode,
) {
    let fg = if a11y.high_contrast_gauges {
        [255, 250, 110, 255]
    } else {
        [210, 245, 255, 255]
    };
    let accent = if a11y.high_contrast_gauges {
        [100, 255, 160, 255]
    } else {
        [95, 225, 255, 255]
    };
    let bg = [12, 18, 28, 200];

    let cx = (w / 2) as i32;
    let cy = (h / 2) as i32;

    // 1. Pitch ladder (-10 and +10 deg rungs rotated by roll angle)
    let bank_rad = (inst.roll_deg as f32).to_radians();
    let cos_b = bank_rad.cos();
    let sin_b = bank_rad.sin();
    let pitch_px_per_deg = 2.4_f32;
    for rung_deg in [-10_i32, 10] {
        let dy_rung = (inst.pitch_deg as f32 - rung_deg as f32) * pitch_px_per_deg;
        if dy_rung.abs() > 70.0 {
            continue;
        }
        let lx = -28.0_f32;
        let rx = 28.0_f32;
        let p0x = cx + (lx * cos_b - dy_rung * sin_b).round() as i32;
        let p0y = cy + (lx * sin_b + dy_rung * cos_b).round() as i32;
        let p1x = cx + (rx * cos_b - dy_rung * sin_b).round() as i32;
        let p1y = cy + (rx * sin_b + dy_rung * cos_b).round() as i32;
        draw_line_2d(rgba, w, h, p0x, p0y, p1x, p1y, accent);
    }

    // 2. Top Compass Heading Tape
    let tape_w = 180;
    let tape_x = cx - tape_w / 2;
    draw_rect(rgba, w, h, tape_x, 8, tape_w, 22, bg);
    draw_text(
        rgba,
        w,
        h,
        cx - 32,
        14,
        &format!("HDG {:03.0}M", inst.heading_mag_deg),
        1,
        fg,
    );

    // 3. Turn-coordinator slip/skid ball at bottom center
    let ball_box_y = h as i32 - 34;
    draw_rect(rgba, w, h, cx - 34, ball_box_y, 68, 18, bg);
    let ball_x = cx + (inst.slip_ball_norm as f32 * 22.0).clamp(-24.0, 24.0) as i32;
    draw_rect(rgba, w, h, ball_x - 4, ball_box_y + 5, 8, 8, fg);

    // 4. Right vertical VSI bar + AGL readout
    let vsi_x = w as i32 - 48;
    let vsi_cy = cy;
    draw_rect(rgba, w, h, vsi_x, vsi_cy - 60, 36, 120, bg);
    let vsi_offset = (-inst.vsi_fpm as f32 / 1500.0 * 52.0).clamp(-52.0, 52.0) as i32;
    draw_rect(rgba, w, h, vsi_x + 4, vsi_cy + vsi_offset - 2, 28, 4, accent);
    draw_text(
        rgba,
        w,
        h,
        w as i32 - 120,
        h as i32 - 22,
        &format!("AGL {:>4.0} FT", inst.radar_alt_agl_ft),
        1,
        fg,
    );

    // 5. Cockpit Glareshield frame bars when in CameraMode::Cockpit
    if cam == CameraMode::Cockpit {
        let gh = (h as i32 * 28) / 100;
        draw_rect(rgba, w, h, 0, h as i32 - gh, w as i32, gh, [24, 28, 34, 235]);
        draw_line_2d(rgba, w, h, 0, h as i32 - gh, w as i32, h as i32 - gh, [68, 76, 88, 255]);
    }
}
