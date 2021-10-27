//! Electronic Flight Bag (EFB) panel showing Dispatch Release margins, Polar & Stability
//! card, TAWS forward VSD terrain profile, and Pilot Qualifications inside `wd-app`.

use crate::session::SimulatorSession;
use wd_cockpit::scan_forward_taws_radar;
use wd_dispatch::{analyze_diversion_and_etp, build_dispatch_release, DispatchRelease, EqualTimePointAnalysis};
use wd_dynamics_bench::{evaluate_stability_and_trim_envelope, StabilityEnvelopeReport};
use wd_logbook::{evaluate_pilot_qualifications, PilotQualificationsReport};
use wd_scenery::WeatherPreset;

#[derive(Debug, Clone)]
pub struct EfbCachedState {
    pub destination_icao: String,
    pub payload_kg: f64,
    pub fuel_fraction: f64,
    pub release: Option<DispatchRelease>,
    pub etp: Option<EqualTimePointAnalysis>,
    pub stability: Option<StabilityEnvelopeReport>,
    pub qualifications: Option<PilotQualificationsReport>,
    pub last_error: Option<String>,
}

impl Default for EfbCachedState {
    fn default() -> Self {
        Self {
            destination_icao: "PAJN".into(),
            payload_kg: 180.0,
            fuel_fraction: 0.85,
            release: None,
            etp: None,
            stability: None,
            qualifications: None,
            last_error: None,
        }
    }
}

impl EfbCachedState {
    pub fn recompute_for_session(&mut self, session: &SimulatorSession) {
        self.last_error = None;
        let wx_preset = WeatherPreset::ScatteredClouds;
        match build_dispatch_release(
            &session.spec.id,
            &session.airport.icao,
            &self.destination_icao,
            session.spec.limits.vno_kt.max(120.0) * 45.0,
            self.payload_kg,
            self.fuel_fraction,
            wx_preset,
        ) {
            Ok(rel) => {
                self.etp = Some(analyze_diversion_and_etp(&session.spec, &rel));
                self.release = Some(rel);
            }
            Err(err) => {
                self.release = None;
                self.etp = None;
                self.last_error = Some(err);
            }
        }
        self.stability = Some(evaluate_stability_and_trim_envelope(
            &session.spec,
            session.spec.mass.max_takeoff_mass_kg,
            (-session.sim.state.pos_ned_m.z * wd_math::M_TO_FT).max(1000.0),
        ));
        self.qualifications = Some(evaluate_pilot_qualifications(&session.logbook));
    }
}

/// Renders interactive Electronic Flight Bag (EFB) window inside desktop `egui` overlay.
pub fn draw_efb_and_taws_window(
    ctx: &egui::Context,
    open: &mut bool,
    session: &SimulatorSession,
    efb: &mut EfbCachedState,
) {
    if !*open {
        return;
    }

    egui::Window::new("Electronic Flight Bag & TAWS VSD")
        .open(open)
        .default_width(410.0)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label("Dest ICAO:");
                ui.text_edit_singleline(&mut efb.destination_icao);
                if ui.button("Compute Release & ETP").clicked() {
                    efb.recompute_for_session(session);
                }
            });
            ui.add(egui::Slider::new(&mut efb.payload_kg, 0.0..=2600.0).text("Payload kg"));
            ui.add(egui::Slider::new(&mut efb.fuel_fraction, 0.25..=1.0).text("Fuel Fraction"));

            if let Some(err) = &efb.last_error {
                ui.colored_label(egui::Color32::LIGHT_RED, format!("Dispatch Error: {}", err));
            }
            if let Some(rel) = &efb.release {
                ui.separator();
                let color = if rel.release_approved {
                    egui::Color32::LIGHT_GREEN
                } else {
                    egui::Color32::YELLOW
                };
                ui.colored_label(
                    color,
                    format!(
                        "{}: {}",
                        rel.release_id,
                        if rel.release_approved { "APPROVED" } else { "HOLD / REJECTED" }
                    ),
                );
                ui.label(format!(
                    "Mass {:.0} kg | Fuel {:.0} kg | T/O {:.0}/{:.0}m | Ldg {:.0}/{:.0}m",
                    rel.loading.evaluation.total_mass_kg,
                    rel.loading.evaluation.fuel_mass_kg,
                    rel.takeoff_runway_check.required_length_factored_m,
                    rel.takeoff_runway_check.available_length_m,
                    rel.landing_runway_check.required_length_factored_m,
                    rel.landing_runway_check.available_length_m
                ));
            }
            if let Some(etp) = &efb.etp {
                ui.label(format!(
                    "Route {:.0} nm | ETP {:.0} nm | PSR {:.0} nm | Alt: {}",
                    etp.route_total_nm,
                    etp.etp_distance_from_dep_nm,
                    etp.psr_distance_from_dep_nm,
                    etp.recommended_alternate
                        .as_ref()
                        .map(|a| a.icao.as_str())
                        .unwrap_or("NONE")
                ));
            }
            if let Some(stab) = &efb.stability {
                ui.separator();
                ui.label(format!(
                    "Stability: Long={}, Dir={} | Xwind Authority {:.1} kt",
                    stab.longitudinally_stable,
                    stab.directionally_stable,
                    stab.nominal_crosswind_authority_kt
                ));
            }

            ui.separator();
            let taws = scan_forward_taws_radar(
                &session.world,
                session.sim.state.pos_ned_m,
                session.sim.last_telemetry.heading_true_deg,
                0.0,
                12.0,
            );
            ui.label(format!(
                "Forward TAWS (12 NM): Peak {:.0} ft | Min Clear {:.0} ft | Alert={}",
                taws.highest_peak_ft, taws.min_clearance_ft, taws.caution_terrain || taws.pull_up_warning
            ));
            if let Some(qual) = &efb.qualifications {
                ui.label(format!(
                    "Qualifications: {}/{} endorsements earned",
                    qual.earned_count,
                    qual.endorsements.len()
                ));
            }
        });
}
