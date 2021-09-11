//! Interactive G1000 MFD Engine/Nearest-Airports/Soaring window and Pilot Logbook/Currency UI.

use crate::session::SimulatorSession;
use wd_aircraft::FlightManual;
use wd_cockpit::{compute_nearest_airports, EngineSystemPage};
use wd_logbook::evaluate_pilot_currency;
use wd_weather::{generate_bulletins_for_region, sample_soaring_vertical_velocity, SpatialWeatherField};

pub fn draw_mfd_and_logbook_windows(
    ctx: &egui::Context,
    session: &mut SimulatorSession,
    show_mfd: &mut bool,
    show_logbook: &mut bool,
) {
    if *show_mfd {
        egui::Window::new("G1000 MFD: Engine, Nearest & Meteorology")
            .open(show_mfd)
            .default_width(380.0)
            .show(ctx, |ui| {
                let (eis, pos_ned, sim_time_s, agl_ft) = {
                    let s = session.active_sim();
                    let manual = FlightManual::build_for_aircraft(&session.spec);
                    let eis = EngineSystemPage::build(&session.spec, &manual, &s.state, &s.last_telemetry);
                    (eis, s.state.pos_ned_m, s.state.sim_time_s, s.last_telemetry.altitude_agl_ft)
                };
                let manual = FlightManual::build_for_aircraft(&session.spec);
                ui.strong(format!("EIS - {} ({:.1} V bus)", session.spec.display_name, eis.bus_volts));
                ui.monospace(format!(
                    "PWR {:.0}% | RPM/N1 {:.0}% | EGT/ITT {:.0} C | OIL {:.0} PSI",
                    eis.power_pct, eis.rpm_or_n1_pct, eis.egt_or_itt_c, eis.oil_psi
                ));
                ui.monospace(format!(
                    "FF {:.1} kg/h | Endurance {:.1}h | Range {:.0}nm | Glide {:.1}nm",
                    eis.fuel_flow_kgph, eis.endurance_hours, eis.range_ring_nm, eis.glideslope_reach_nm
                ));

                ui.separator();
                ui.strong("CAS Messages");
                if session.cas.messages.is_empty() {
                    ui.small("NO ACTIVE WARNINGS OR CAUTIONS");
                } else {
                    for msg in &session.cas.messages {
                        ui.small(format!("[{:?}] {}", msg.severity, msg.text));
                    }
                    if ui.button("Acknowledge CAS").clicked() {
                        session.cas.acknowledge_all();
                    }
                }

                ui.separator();
                ui.strong("Nearest Airports");
                let ac_geo = session.airport.tangent_frame().ned_to_geo(pos_ned);
                for ap in compute_nearest_airports(ac_geo, &manual, agl_ft).iter().take(4) {
                    ui.small(format!(
                        "{:<5} BRG {:03.0}  {:.0}nm  RWY {:.0}m  GlideOK={}",
                        ap.icao, ap.bearing_true_deg, ap.distance_nm, ap.longest_runway_m, ap.within_glide_range
                    ));
                }

                ui.separator();
                let met = SpatialWeatherField::from_surface(
                    session.weather.wind.surface_from_deg,
                    session.weather.wind.surface_speed_mps * wd_math::MPS_TO_KT,
                    session.weather.wind.gust_speed_mps * wd_math::MPS_TO_KT,
                    session.weather.atmosphere,
                );
                let wind_here = met.sample_wind_ned(
                    pos_ned,
                    (agl_ft * 0.3048).max(0.0),
                    sim_time_s,
                );
                let soar = sample_soaring_vertical_velocity(
                    &session.world,
                    pos_ned,
                    wind_here,
                    (agl_ft * 0.3048).max(0.0),
                    session.lighting.sun_elevation_deg,
                    session.weather.cloud_coverage,
                );
                ui.strong(format!("Spatial Met | Freezing Lvl {:.0} ft", met.freezing_level_ft()));
                ui.small(format!(
                    "Vertical Air: ridge {:+.1} m/s | thermal {:+.1} m/s | wave {:+.1} m/s",
                    soar.ridge_updraft_mps, soar.thermal_updraft_mps, soar.mountain_wave_mps
                ));
                for b in generate_bulletins_for_region(session.airport.region, &session.weather).iter().take(2) {
                    ui.small(&b.headline);
                }
            });
    }

    if *show_logbook {
        egui::Window::new("Pilot Logbook & Part 61 Currency")
            .open(show_logbook)
            .default_width(360.0)
            .show(ctx, |ui| {
                let totals = session.logbook.totals();
                let cur = evaluate_pilot_currency(&session.logbook);
                ui.strong(format!(
                    "Pilot: {} ({})",
                    session.logbook.pilot_name, session.logbook.certificate_number
                ));
                ui.label(format!(
                    "Total {:.2} hr | Rotor {:.2} hr | Turbine {:.2} hr | Landings {}",
                    totals.total_hours, totals.rotorcraft_hours, totals.turbine_hours, totals.total_landings
                ));
                ui.small(format!(
                    "Currency: Day={} Night={} IFR={} Alpine={}",
                    cur.day_passenger_current,
                    cur.night_passenger_current,
                    cur.ifr_approach_current,
                    cur.alpine_endorsement
                ));
                ui.separator();
                for e in session.logbook.entries.iter().rev().take(6) {
                    ui.small(format!(
                        "#{} {} {}->{} {:.2}hr ({})",
                        e.entry_index, e.aircraft_id, e.departure_icao, e.arrival_icao, e.duration_hours, e.remarks
                    ));
                }
            });
    }
}
