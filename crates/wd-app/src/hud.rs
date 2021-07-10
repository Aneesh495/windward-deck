//! Crisp vector cockpit gauges (Artificial Horizon, ASI, ALT, VSI, HSI, Rotor/Engine, PAPI) via egui Painter.

use crate::session::SimulatorSession;
use egui::{Align2, Color32, FontId, Pos2, Rect, Stroke, Vec2};
use wd_scenery::PapiIndication;

pub fn draw_cockpit_hud(ctx: &egui::Context, session: &SimulatorSession) {
    let screen = ctx.screen_rect();
    let painter = ctx.layer_painter(egui::LayerId::new(
        egui::Order::Background,
        egui::Id::new("wd_cockpit_hud"),
    ));
    let inst = &session.instruments;
    let a11y = &session.a11y;
    let scale = a11y.hud_font_scale;

    let bg = if a11y.high_contrast_gauges {
        Color32::from_rgba_unmultiplied(8, 10, 14, 225)
    } else {
        Color32::from_rgba_unmultiplied(12, 18, 26, 175)
    };
    let fg = if a11y.high_contrast_gauges {
        Color32::from_rgb(255, 245, 95)
    } else {
        Color32::from_rgb(225, 244, 255)
    };
    let accent = if a11y.high_contrast_gauges {
        Color32::from_rgb(100, 255, 160)
    } else {
        Color32::from_rgb(90, 225, 255)
    };

    // Bottom cockpit PFD instrument strip
    let pfd_w = 540.0;
    let pfd_h = 136.0;
    let pfd_rect = Rect::from_min_size(
        Pos2::new((screen.width() - pfd_w) * 0.5, screen.bottom() - pfd_h - 12.0),
        Vec2::new(pfd_w, pfd_h),
    );
    painter.rect_filled(pfd_rect, 10.0, bg);
    painter.rect_stroke(pfd_rect, 10.0, Stroke::new(1.5, Color32::from_gray(90)), egui::StrokeKind::Inside);

    // 1. Airspeed tape (left)
    let asi_rect = Rect::from_min_size(Pos2::new(pfd_rect.left() + 14.0, pfd_rect.top() + 14.0), Vec2::new(108.0, 108.0));
    painter.rect_filled(asi_rect, 6.0, Color32::from_rgba_unmultiplied(20, 28, 38, 220));
    painter.text(
        Pos2::new(asi_rect.center().x, asi_rect.top() + 14.0),
        Align2::CENTER_CENTER,
        "KIAS",
        FontId::monospace(11.0 * scale),
        accent,
    );
    painter.text(
        asi_rect.center(),
        Align2::CENTER_CENTER,
        format!("{:.0}", inst.ias_kt),
        FontId::monospace(24.0 * scale),
        fg,
    );
    painter.text(
        Pos2::new(asi_rect.center().x, asi_rect.bottom() - 16.0),
        Align2::CENTER_CENTER,
        format!("TAS {:.0} | M{:.2}", inst.tas_kt, inst.mach),
        FontId::monospace(10.0 * scale),
        Color32::LIGHT_GRAY,
    );

    // 2. Attitude Indicator / Artificial Horizon (center-left)
    let ai_center = Pos2::new(pfd_rect.left() + 196.0, pfd_rect.center().y);
    let ai_radius = 52.0;
    painter.circle_filled(ai_center, ai_radius, Color32::from_rgb(38, 92, 152));
    let bank_rad = (inst.roll_deg as f32).to_radians();
    let pitch_off = (inst.pitch_deg as f32 * 1.6).clamp(-36.0, 36.0);
    let hx = bank_rad.cos() * 44.0;
    let hy = bank_rad.sin() * 44.0;
    let p_center = Pos2::new(ai_center.x, ai_center.y + pitch_off);
    // Ground brown lower wedge indicator line + horizon
    painter.line_segment(
        [Pos2::new(p_center.x - hx, p_center.y + hy), Pos2::new(p_center.x + hx, p_center.y - hy)],
        Stroke::new(2.5, Color32::from_rgb(245, 220, 110)),
    );
    // Center aircraft symbol
    painter.line_segment(
        [Pos2::new(ai_center.x - 16.0, ai_center.y), Pos2::new(ai_center.x + 16.0, ai_center.y)],
        Stroke::new(2.5, Color32::from_rgb(255, 160, 40)),
    );
    painter.circle_stroke(ai_center, ai_radius, Stroke::new(1.5, Color32::GRAY));

    // Slip/skid ball below AI
    let ball_x = ai_center.x + (inst.slip_ball_norm as f32 * 18.0);
    painter.circle_filled(Pos2::new(ball_x, ai_center.y + ai_radius - 6.0), 4.0, Color32::WHITE);

    // 3. Altimeter & VSI (center-right)
    let alt_rect = Rect::from_min_size(Pos2::new(pfd_rect.left() + 266.0, pfd_rect.top() + 14.0), Vec2::new(134.0, 108.0));
    painter.rect_filled(alt_rect, 6.0, Color32::from_rgba_unmultiplied(20, 28, 38, 220));
    painter.text(
        Pos2::new(alt_rect.center().x, alt_rect.top() + 14.0),
        Align2::CENTER_CENTER,
        format!("ALT MSL ({:.2})", inst.kollsman_inhg),
        FontId::monospace(10.0 * scale),
        accent,
    );
    painter.text(
        Pos2::new(alt_rect.center().x, alt_rect.center().y - 6.0),
        Align2::CENTER_CENTER,
        format!("{:.0}", inst.baro_alt_ft),
        FontId::monospace(22.0 * scale),
        fg,
    );
    painter.text(
        Pos2::new(alt_rect.center().x, alt_rect.bottom() - 28.0),
        Align2::CENTER_CENTER,
        format!("AGL {:.0} ft", inst.radar_alt_agl_ft),
        FontId::monospace(10.5 * scale),
        Color32::from_rgb(160, 235, 170),
    );
    painter.text(
        Pos2::new(alt_rect.center().x, alt_rect.bottom() - 12.0),
        Align2::CENTER_CENTER,
        format!("VSI {:+.0} fpm", inst.vsi_fpm),
        FontId::monospace(10.5 * scale),
        Color32::LIGHT_GRAY,
    );

    // 4. HSI Heading + Engine / Rotor RPM + Flaps / Gear (right)
    let hsi_rect = Rect::from_min_size(Pos2::new(pfd_rect.left() + 412.0, pfd_rect.top() + 14.0), Vec2::new(114.0, 108.0));
    painter.rect_filled(hsi_rect, 6.0, Color32::from_rgba_unmultiplied(20, 28, 38, 220));
    painter.text(
        Pos2::new(hsi_rect.center().x, hsi_rect.top() + 14.0),
        Align2::CENTER_CENTER,
        format!("HDG {:03.0}M", inst.heading_mag_deg),
        FontId::monospace(13.0 * scale),
        accent,
    );
    let eng_label = if session.spec.family.is_rotorcraft() {
        format!("RRPM {:.0}%\nENG {:.0}%", inst.rotor_rpm_pct, inst.engine_rpm_or_n1_pct)
    } else {
        format!(
            "PWR {:.0}%\nFLP {:.0} | {}",
            inst.engine_rpm_or_n1_pct,
            inst.flaps_deg,
            if inst.gear_down_lights { "GEAR DN" } else { "GEAR UP" }
        )
    };
    painter.text(
        Pos2::new(hsi_rect.center().x, hsi_rect.center().y + 6.0),
        Align2::CENTER_CENTER,
        eng_label,
        FontId::monospace(11.0 * scale),
        fg,
    );
    painter.text(
        Pos2::new(hsi_rect.center().x, hsi_rect.bottom() - 12.0),
        Align2::CENTER_CENTER,
        format!("FUEL {:.0} kg", inst.fuel_total_kg),
        FontId::monospace(10.0 * scale),
        Color32::LIGHT_GRAY,
    );

    // 5. Compact NAV1 CDI / DME / Transponder ribbon above PFD
    let nav_rect = Rect::from_min_size(
        Pos2::new(pfd_rect.left(), pfd_rect.top() - 26.0),
        Vec2::new(pfd_w, 22.0),
    );
    painter.rect_filled(nav_rect, 4.0, bg);
    let cdi_bar_cx = nav_rect.center().x + (session.avionics.nav1_cdi_dots as f32 * 18.0).clamp(-36.0, 36.0);
    painter.text(
        Pos2::new(nav_rect.left() + 10.0, nav_rect.center().y),
        Align2::LEFT_CENTER,
        format!(
            "NAV1 {:.2} {} DME {:.1}nm {}",
            session.radio_stack.nav1_active_mhz,
            session.avionics.nav1_ident,
            session.avionics.nav1_dme_nm,
            session.avionics.nav1_to_from
        ),
        FontId::monospace(10.5 * scale),
        accent,
    );
    painter.circle_filled(
        Pos2::new(cdi_bar_cx, nav_rect.center().y),
        4.0,
        Color32::from_rgb(255, 110, 240),
    );
    painter.text(
        Pos2::new(nav_rect.right() - 10.0, nav_rect.center().y),
        Align2::RIGHT_CENTER,
        format!("XPDR {}", session.avionics.transponder_squawk),
        FontId::monospace(10.5 * scale),
        fg,
    );

    // Top-right PAPI & Annunciator Strip
    if let Some(papi) = inst.papi {
        let papi_rect = Rect::from_min_size(Pos2::new(screen.right() - 250.0, 44.0), Vec2::new(238.0, 32.0));
        painter.rect_filled(papi_rect, 6.0, bg);
        let col = match papi {
            PapiIndication::OnGlideTwoWhiteTwoRed => Color32::from_rgb(110, 245, 145),
            _ => Color32::from_rgb(255, 200, 90),
        };
        painter.text(
            papi_rect.center(),
            Align2::CENTER_CENTER,
            a11y.papi_label(papi),
            FontId::monospace(11.5 * scale),
            col,
        );
    }

    // Active Mission Banner + Annunciators
    let mut alert_y = 82.0;
    for ann in &inst.annunciators {
        let r = Rect::from_min_size(Pos2::new(screen.right() - 290.0, alert_y), Vec2::new(278.0, 24.0));
        let fill = if ann.critical {
            Color32::from_rgba_unmultiplied(180, 28, 28, 225)
        } else {
            Color32::from_rgba_unmultiplied(170, 120, 20, 220)
        };
        painter.rect_filled(r, 4.0, fill);
        painter.text(
            r.center(),
            Align2::CENTER_CENTER,
            &ann.message,
            FontId::monospace(10.5 * scale),
            Color32::WHITE,
        );
        alert_y += 28.0;
    }

    if a11y.show_instrument_annotations {
        let ann_rect = Rect::from_min_size(Pos2::new(12.0, screen.bottom() - 148.0), Vec2::new(230.0, 136.0));
        painter.rect_filled(ann_rect, 8.0, bg);
        let mut y = ann_rect.top() + 10.0;
        for ann in inst.annotations.iter().take(4) {
            painter.text(
                Pos2::new(ann_rect.left() + 10.0, y),
                Align2::LEFT_TOP,
                format!("{}: {}", ann.gauge_id, ann.readout),
                FontId::monospace(10.5 * scale),
                fg,
            );
            y += 16.0;
            painter.text(
                Pos2::new(ann_rect.left() + 14.0, y),
                Align2::LEFT_TOP,
                &ann.guidance_hint,
                FontId::proportional(9.5 * scale),
                Color32::LIGHT_GRAY,
            );
            y += 15.0;
        }
    }
}
