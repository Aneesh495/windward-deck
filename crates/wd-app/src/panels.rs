//! Interactive egui control panels: Picker, Missions, Checklist, Moving Map, Calibration, Replay, A11y.

use crate::session::{SessionMode, SimulatorSession};
use egui::ColorImage;
use wd_aircraft::{all_aircraft, ShippedAircraftId};
use wd_cockpit::CameraMode;
use wd_controls::ControlAxis;
use wd_missions::all_missions;
use wd_scenery::{all_airports, TimeOfDayPreset, WeatherPreset};
use wd_sim::{SimProfile, TimeAccel};

#[derive(Default)]
pub struct UiPanelState {
    pub show_picker: bool,
    pub show_missions: bool,
    pub show_checklist: bool,
    pub show_map: bool,
    pub show_calibration: bool,
    pub show_diagnostics: bool,
    pub show_nav_atis: bool,
    pub show_wb_systems: bool,
    pub show_mfd: bool,
    pub show_logbook: bool,
    pub show_efb: bool,
    pub efb_cache: crate::panels_and_hud_ext::EfbCachedState,
    pub route_dest_icao: String,
    pub selected_aircraft: Option<ShippedAircraftId>,
    pub selected_icao: String,
    pub selected_weather: WeatherPreset,
    pub selected_time: TimeOfDayPreset,
    pub selected_profile: SimProfile,
    pub spawn_parking_stand: bool,
    map_texture: Option<egui::TextureHandle>,
    map_refresh_counter: u32,
}

impl UiPanelState {
    pub fn init_from_session(session: &SimulatorSession) -> Self {
        Self {
            show_picker: false,
            show_missions: false,
            show_checklist: true,
            show_map: true,
            show_calibration: false,
            show_diagnostics: false,
            show_nav_atis: false,
            show_wb_systems: false,
            show_mfd: false,
            show_logbook: false,
            show_efb: false,
            efb_cache: crate::panels_and_hud_ext::EfbCachedState::default(),
            route_dest_icao: "KSQL".into(),
            selected_aircraft: Some(ShippedAircraftId::Wd172Skycrest),
            selected_icao: session.airport.icao.clone(),
            selected_weather: session.weather.preset,
            selected_time: session.weather.time_of_day,
            selected_profile: session.active_sim().profile,
            spawn_parking_stand: true,
            map_texture: None,
            map_refresh_counter: 0,
        }
    }

    pub fn draw_ui(&mut self, ctx: &egui::Context, session: &mut SimulatorSession) {
        // Top Flight Deck Bar
        egui::TopBottomPanel::top("wd_top_bar").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.strong("WINDWARD DECK");
                ui.separator();
                ui.label(format!("{} @ {}", session.spec.display_name, session.airport.icao));
                ui.separator();
                if ui.button(if session.paused { "Resume" } else { "Pause" }).clicked() {
                    session.paused = !session.paused;
                }
                if ui.button(format!("Cam: {}", session.camera.mode.display_name())).clicked() {
                    session.camera.mode = session.camera.mode.next();
                }
                let accel_lbl = match session.sim.time_accel {
                    TimeAccel::X1 => "1x",
                    TimeAccel::X2 => "2x",
                    TimeAccel::X4 => "4x",
                };
                if ui.button(format!("Rate: {}", accel_lbl)).clicked() {
                    let next = match session.sim.time_accel {
                        TimeAccel::X1 => TimeAccel::X2,
                        TimeAccel::X2 => TimeAccel::X4,
                        TimeAccel::X4 => TimeAccel::X1,
                    };
                    session.sim.time_accel = next;
                    if let Some(r) = &mut session.mission_runner {
                        r.sim.time_accel = next;
                    }
                }
                ui.separator();
                ui.toggle_value(&mut self.show_picker, "Aircraft & Airport");
                ui.toggle_value(&mut self.show_missions, "School & Campaign (24)");
                ui.toggle_value(&mut self.show_checklist, "Checklist");
                ui.toggle_value(&mut self.show_map, "Offline Map");
                ui.toggle_value(&mut self.show_calibration, "Controls & A11y");
                ui.toggle_value(&mut self.show_diagnostics, "Telemetry");
                ui.toggle_value(&mut self.show_nav_atis, "Nav & ATIS");
                ui.toggle_value(&mut self.show_wb_systems, "W&B & Failures");
                ui.toggle_value(&mut self.show_mfd, "G1000 MFD");
                ui.toggle_value(&mut self.show_logbook, "Logbook");
                ui.toggle_value(&mut self.show_efb, "EFB & TAWS");
                if session.mode == SessionMode::Mission {
                    ui.checkbox(&mut session.auto_pilot_assist, "Auto-Demo Pilot");
                }
                if ui.button("Replay Recording").clicked() {
                    session.start_replay_from_current_recorder();
                }
            });
        });

        // Airport & Aircraft Picker Window
        if self.show_picker {
            egui::Window::new("Free Flight: Aircraft, Airport & Weather")
                .open(&mut self.show_picker)
                .show(ctx, |ui| {
                    ui.label("Aircraft Family:");
                    for ac in all_aircraft() {
                        let id_enum = ShippedAircraftId::ALL
                            .iter()
                            .copied()
                            .find(|id| id.as_str() == ac.id)
                            .unwrap();
                        let selected = self.selected_aircraft == Some(id_enum);
                        if ui
                            .selectable_label(selected, format!("{} ({})", ac.display_name, ac.family.display_name()))
                            .clicked()
                        {
                            self.selected_aircraft = Some(id_enum);
                        }
                    }
                    ui.separator();
                    ui.label("Airport / Region:");
                    egui::ScrollArea::vertical().max_height(140.0).show(ui, |ui| {
                        for ap in all_airports() {
                            let lbl = format!("{} - {} ({})", ap.icao, ap.name, ap.region.display_name());
                            if ui.selectable_label(self.selected_icao == ap.icao, lbl).clicked() {
                                self.selected_icao = ap.icao.clone();
                            }
                        }
                    });
                    ui.separator();
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.selected_profile, SimProfile::Assisted, "Assisted");
                        ui.selectable_value(&mut self.selected_profile, SimProfile::Advanced, "Advanced");
                        ui.checkbox(&mut self.spawn_parking_stand, "Start on Parking Stand");
                    });
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_label("Weather")
                            .selected_text(self.selected_weather.display_name())
                            .show_ui(ui, |ui| {
                                for wp in [
                                    WeatherPreset::Clear,
                                    WeatherPreset::ScatteredClouds,
                                    WeatherPreset::Overcast,
                                    WeatherPreset::CrosswindGusts,
                                    WeatherPreset::RainMist,
                                    WeatherPreset::AlpineTurbulence,
                                ] {
                                    ui.selectable_value(&mut self.selected_weather, wp, wp.display_name());
                                }
                            });
                    });
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_label("Time")
                            .selected_text(self.selected_time.display_name())
                            .show_ui(ui, |ui| {
                                for tp in [
                                    TimeOfDayPreset::Dawn,
                                    TimeOfDayPreset::Morning,
                                    TimeOfDayPreset::Noon,
                                    TimeOfDayPreset::GoldenHour,
                                    TimeOfDayPreset::Dusk,
                                    TimeOfDayPreset::Night,
                                ] {
                                    ui.selectable_value(&mut self.selected_time, tp, tp.display_name());
                                }
                            });
                    });
                    if ui.button("Launch Free Flight").clicked() {
                        if let Some(ac_id) = self.selected_aircraft {
                            let _ = session.switch_free_flight(
                                ac_id,
                                &self.selected_icao,
                                self.selected_profile,
                                self.selected_weather,
                                self.selected_time,
                                self.spawn_parking_stand,
                            );
                        }
                    }
                });
        }

        // Flight School & Campaign Browser
        if self.show_missions {
            egui::Window::new("Flight School & Progression Campaign")
                .open(&mut self.show_missions)
                .default_width(420.0)
                .show(ctx, |ui| {
                    ui.label(format!(
                        "Completed Missions: {} | Total Flight Hours: {:.2}",
                        session.campaign_progress.records.values().filter(|r| r.completions > 0).count(),
                        session.campaign_progress.total_flight_hours
                    ));
                    ui.separator();
                    egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                        for m in all_missions() {
                            ui.group(|ui| {
                                ui.horizontal(|ui| {
                                    ui.strong(&m.title);
                                    if ui.button("Start").clicked() {
                                        let _ = session.load_mission(&m.id);
                                    }
                                });
                                ui.label(format!(
                                    "{} @ {} | {:?} | {:?}",
                                    m.aircraft_id.as_str(),
                                    m.airport_icao,
                                    m.profile,
                                    m.weather
                                ));
                                ui.small(&m.briefing);
                            });
                        }
                    });
                });
        }

        // Interactive Checklist Drawer
        if self.show_checklist {
            egui::Window::new("Aircraft Checklist")
                .open(&mut self.show_checklist)
                .default_pos([12.0, 48.0])
                .default_width(240.0)
                .show(ctx, |ui| {
                    ui.label(format!(
                        "Completion: {:.0}%",
                        session.checklist.completion_fraction() * 100.0
                    ));
                    for item in &mut session.checklist.items {
                        ui.horizontal(|ui| {
                            let mark = if item.verified { "[OK]" } else { "[  ]" };
                            ui.monospace(mark);
                            ui.label(&item.label);
                            ui.small(&item.target_hint);
                        });
                    }
                });
        }

        // Moving Offline Vector & Elevation Map
        if self.show_map {
            self.map_refresh_counter += 1;
            if self.map_texture.is_none() || self.map_refresh_counter % 15 == 0 {
                let rgba = session.render_offline_map(200, 200);
                let img = ColorImage::from_rgba_unmultiplied([200, 200], &rgba);
                self.map_texture = Some(ctx.load_texture("wd_offline_map", img, egui::TextureOptions::LINEAR));
            }
            egui::Window::new("Offline Sectional Map")
                .open(&mut self.show_map)
                .default_pos([ctx.screen_rect().right() - 235.0, 140.0])
                .default_width(216.0)
                .show(ctx, |ui| {
                    if let Some(tex) = &self.map_texture {
                        ui.image((tex.id(), egui::vec2(200.0, 200.0)));
                    }
                    ui.small(format!(
                        "Center: {} | Track pts: {}",
                        session.airport.icao,
                        session.track_history_ned.len()
                    ));
                });
        }

        // Controls, Calibration & Accessibility Window
        if self.show_calibration {
            egui::Window::new("Controls, Calibration & Accessibility")
                .open(&mut self.show_calibration)
                .show(ctx, |ui| {
                    ui.label(format!("Controller Status: {:?}", session.controller_health.status));
                    if let Some(name) = &session.controller_health.active_device_name {
                        ui.label(format!("Device: {}", name));
                    }
                    ui.separator();
                    ui.strong("Accessibility Settings");
                    ui.checkbox(&mut session.a11y.high_contrast_gauges, "High-Contrast Instrument Mode");
                    ui.checkbox(&mut session.a11y.colorblind_safe_markers, "Colorblind-Safe PAPI Labels");
                    ui.checkbox(&mut session.a11y.show_instrument_annotations, "Instrument Callout Annotations");
                    ui.add(egui::Slider::new(&mut session.a11y.hud_font_scale, 0.85..=1.75).text("HUD Font Scale"));
                    ui.separator();
                    ui.strong("Primary Control Inputs (Keyboard / HOTAS)");
                    ui.label(format!(
                        "Roll: {:+.2} | Pitch: {:+.2} | Yaw: {:+.2} | Thr: {:.2} | Col: {:.2}",
                        session.inputs.aileron,
                        session.inputs.elevator,
                        session.inputs.rudder,
                        session.inputs.throttle,
                        session.inputs.collective
                    ));
                    if let Some(curve) = session.binding_profile.axes.get_mut(&ControlAxis::Roll) {
                        ui.add(egui::Slider::new(&mut curve.deadzone, 0.0..=0.25).text("Roll Deadzone"));
                        ui.add(egui::Slider::new(&mut curve.expo, 0.0..=0.85).text("Roll Expo"));
                    }
                });
        }

        // Telemetry & Scenery Diagnostics Window
        if self.show_diagnostics {
            egui::Window::new("Simulation, Scenery & Frame Pacing")
                .open(&mut self.show_diagnostics)
                .show(ctx, |ui| {
                    let s = session.active_sim();
                    let t = &s.last_telemetry;
                    ui.monospace(format!(
                        "Tick: {} | Time: {:.2}s | Airborne: {:.1}s\nCrash: {:?} | OnGround: {}\nEnergy: {:.3e} J",
                        t.tick_count, t.sim_time_s, s.state.airborne_time_s, t.crash, t.on_ground, t.total_mechanical_energy_j
                    ));
                    ui.separator();
                    let st = &session.streamer.telemetry;
                    ui.monospace(format!(
                        "Tiles: {} resident / {} active\nCache: {:.2} MB | Rebase Count: {}\nLast Stream: {:.2} ms | Sim: {:.2} ms | Render: {:.2} ms",
                        st.resident_tiles,
                        st.active_tiles,
                        st.cache_bytes as f64 / (1024.0 * 1024.0),
                        st.rebase_count,
                        session.pacing.last_stream_update_ms,
                        session.pacing.last_sim_step_ms,
                        session.pacing.last_render_ms
                    ));
                    if ui.button("Cycle Camera Mode").clicked() {
                        session.camera.mode = match session.camera.mode {
                            CameraMode::Cockpit => CameraMode::ExternalChase,
                            _ => CameraMode::Cockpit,
                        };
                    }
                    if let Some(deb) = &session.last_debrief {
                        ui.separator();
                        ui.strong(format!("Debrief Grade: {}", deb.overall_grade));
                        ui.small(format!(
                            "Max Bank {:.1} | Max G {:.2} | Fuel {:.1} kg",
                            deb.max_bank_deg, deb.max_load_factor_g, deb.fuel_burned_kg
                        ));
                    }
                });
        }

        // Navigation, Airway Flight Plan & ATIS Window
        if self.show_nav_atis {
            egui::Window::new("Navigation, Airways & ATIS")
                .open(&mut self.show_nav_atis)
                .default_width(360.0)
                .show(ctx, |ui| {
                    ui.strong(format!(
                        "{} ATIS Information {} ({:.2} MHz)",
                        session.atis.airport_icao,
                        session.atis.info_letter,
                        session.atis.freq_mhz
                    ));
                    ui.small(format!("METAR: {}", session.atis.metar.raw_text));
                    ui.separator();
                    ui.horizontal(|ui| {
                        ui.label("Dest ICAO:");
                        ui.text_edit_singleline(&mut self.route_dest_icao);
                        if ui.button("Solve Airway Route").clicked() {
                            let target = self.route_dest_icao.trim().to_ascii_uppercase();
                            let _ = session.plan_route_to(&target, 9000.0);
                        }
                    });
                    if let Some(route) = &session.active_route {
                        ui.label(format!(
                            "{} -> {} | {:.1} NM | ETE {:.0} min | Fuel {:.1} kg",
                            route.flight_plan.departure_icao,
                            route.flight_plan.destination_icao,
                            route.flight_plan.total_distance_nm,
                            route.flight_plan.total_ete_min,
                            route.total_required_fuel_kg
                        ));
                        ui.small(format!("Airways: {}", route.airway_hops.join(" -> ")));
                    }
                });
        }

        // Weight & Balance, Performance & Emergency Systems Window
        if self.show_wb_systems {
            egui::Window::new("Weight, Balance, Performance & Systems")
                .open(&mut self.show_wb_systems)
                .default_width(360.0)
                .show(ctx, |ui| {
                    let wb = session.current_weight_balance();
                    let perf = session.current_performance_card();
                    ui.label(format!(
                        "Gross: {:.1} kg | CG: {:.3} m ({:.1}% MAC) | Legal: {}",
                        wb.total_mass_kg, wb.cg_longitudinal_m, wb.cg_percent_mac, wb.flight_legal
                    ));
                    ui.small(format!(
                        "DA: {:.0} ft | VR {:.0} kt | T/O Roll {:.0} m | ROC {:.0} fpm",
                        perf.density_altitude_ft,
                        perf.vr_corrected_kt,
                        perf.takeoff_ground_roll_m,
                        perf.estimated_roc_fpm
                    ));
                    ui.separator();
                    ui.strong(format!("ATC ({} Pattern Traffic) & TCAS", session.traffic_mgr.traffic.len()));
                    ui.horizontal(|ui| {
                        if ui.button("Req Taxi").clicked() {
                            session.request_atc_taxi();
                        }
                        if ui.button("Req T/O").clicked() {
                            session.request_atc_takeoff();
                        }
                    });
                    ui.small(format!(
                        "TCAS: {} ({:.1} nm) | Incursion: {}",
                        session.last_tcas.callout_text,
                        session.last_tcas.slant_range_nm,
                        session.last_incursion.active
                    ));
                    if let Some(last) = session.atc.radio_log.last() {
                        ui.small(format!("ATC: {}", last.spoken_text));
                    }
                    ui.separator();
                    ui.strong("Failure & De-Ice Controls");
                    ui.checkbox(&mut session.sim.systems.pitot_heat_on, "Pitot Heat");
                    ui.checkbox(&mut session.sim.systems.airframe_deice_on, "Airframe De-Ice");
                    ui.checkbox(&mut session.sim.failures.engine_failed, "Inject Engine Failure");
                    ui.checkbox(&mut session.sim.failures.alternator_failed, "Inject Alternator Failure");
                    ui.checkbox(&mut session.sim.failures.pitot_blocked, "Inject Pitot Blockage");
                });
        }

        crate::mfd_and_logbook_ui::draw_mfd_and_logbook_windows(
            ctx,
            session,
            &mut self.show_mfd,
            &mut self.show_logbook,
        );
        crate::panels_and_hud_ext::draw_efb_and_taws_window(
            ctx,
            &mut self.show_efb,
            session,
            &mut self.efb_cache,
        );
    }
}
