//! Flight, mission, replay, weight-and-balance, and JSBSim CLI handlers.

use std::path::{Path, PathBuf};
use wd_aircraft::{
    all_aircraft, compute_performance_card, get_aircraft_by_id, liveries_for_aircraft,
    ShippedAircraftId, WeightBalanceManifest,
};
use wd_controls::FlightReplay;
use wd_math::{AtmosphereState, WindField};
use wd_missions::{all_missions, get_mission_by_id, AutoFlightPilot};
use wd_scenery::{
    get_airport_by_icao, SceneryWorld, TimeOfDayPreset, WeatherCondition, WeatherPreset,
};
use wd_sim::{
    run_jsbsim_reference_suite, solve_steady_trim, ControlInputs, FlightSimulator, SimProfile,
    FIXED_SIM_DT,
};

pub fn handle_fly(
    aircraft_id: &str,
    airport_icao: &str,
    duration_s: f64,
    throttle: f64,
    weather_name: &str,
    json_out: bool,
    csv_out: Option<&Path>,
) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft_id).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao(airport_icao).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap.clone());
    let wx_preset = parse_weather_preset(weather_name)?;
    let rwy = ap.primary_runway();
    let wx = WeatherCondition::from_presets(wx_preset, TimeOfDayPreset::Morning, rwy.end_a.heading_true_deg);

    let mut sim = FlightSimulator::new(spec.clone(), SimProfile::Assisted, wx.atmosphere, wx.wind, 42)
        .map_err(|e| e.to_string())?;
    if spec.family.is_rotorcraft() {
        sim.place_on_ground(0.0, 0.0, rwy.end_a.heading_true_deg, &world, true);
    } else {
        sim.place_on_ground(
            rwy.end_a.threshold_north_m + rwy.end_a.heading_true_deg.to_radians().cos() * 30.0,
            rwy.end_a.threshold_east_m + rwy.end_a.heading_true_deg.to_radians().sin() * 30.0,
            rwy.end_a.heading_true_deg,
            &world,
            true,
        );
    }

    let ticks = (duration_s.clamp(1.0, 120.0) / FIXED_SIM_DT).round() as usize;
    let mut csv_rows = Vec::with_capacity(ticks / 12 + 1);
    for t in 0..ticks {
        let mut inp = ControlInputs {
            throttle: throttle.clamp(0.0, 1.0),
            collective: if spec.family.is_rotorcraft() { 0.62 } else { 0.0 },
            ..Default::default()
        };
        if !spec.family.is_rotorcraft() && sim.last_telemetry.ias_kt > spec.limits.vr_kt {
            inp.elevator = -0.22;
        }
        sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?;
        if t % 12 == 0 {
            let tel = &sim.last_telemetry;
            csv_rows.push(format!(
                "{:.2},{:.2},{:.2},{:.2},{:.2},{:.2}",
                tel.sim_time_s, tel.ias_kt, tel.altitude_msl_ft, tel.altitude_agl_ft, tel.vsi_fpm, tel.pitch_deg
            ));
        }
    }

    if let Some(p) = csv_out {
        if let Some(par) = p.parent() {
            std::fs::create_dir_all(par).map_err(|e| e.to_string())?;
        }
        let body = format!("time_s,ias_kt,alt_msl_ft,alt_agl_ft,vsi_fpm,pitch_deg\n{}\n", csv_rows.join("\n"));
        std::fs::write(p, body).map_err(|e| e.to_string())?;
    }

    if json_out {
        println!("{}", serde_json::to_string_pretty(&sim.last_telemetry).map_err(|e| e.to_string())?);
    } else {
        let t = &sim.last_telemetry;
        println!(
            "Flight {} @ {} ({:.1}s): IAS={:.1}kt ALT={:.0}ft AGL={:.0}ft VSI={:+.0}fpm Crash={:?}",
            spec.display_name, ap.icao, t.sim_time_s, t.ias_kt, t.altitude_msl_ft, t.altitude_agl_ft, t.vsi_fpm, t.crash
        );
    }
    Ok(())
}

pub fn handle_mission(mission_id: Option<&str>, list_all: bool, json_out: bool) -> Result<(), String> {
    if list_all || mission_id.is_none() {
        let ms = all_missions();
        if json_out {
            println!("{}", serde_json::to_string_pretty(&ms).map_err(|e| e.to_string())?);
        } else {
            println!("{:<32} {:<20} {:<18} {:<6}", "MISSION ID", "CATEGORY", "AIRCRAFT", "AIRPORT");
            for m in ms {
                println!(
                    "{:<32} {:<20} {:<18} {:<6}",
                    m.id,
                    format!("{:?}", m.category),
                    m.aircraft_id.as_str(),
                    m.airport_icao
                );
            }
        }
        return Ok(());
    }

    let id = mission_id.unwrap();
    let spec = get_mission_by_id(id).map_err(|e| e.to_string())?;
    let (out, rep) = AutoFlightPilot::fly_mission(spec).map_err(|e| e.to_string())?;
    if json_out {
        println!("{}", serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Mission {} [passed={}, score={}] gates={}/{} airborne={:.1}s hover={:.1}s max_sink={:.2}m/s ticks={}",
            out.mission_id,
            out.passed,
            out.score,
            out.gates_cleared,
            out.total_gates,
            out.airborne_duration_s,
            out.hover_hold_s,
            out.max_touchdown_sink_mps,
            rep.total_ticks
        );
    }
    if !out.passed {
        return Err(format!("mission '{}' failed: {:?}", out.mission_id, out.failure_reason));
    }
    Ok(())
}

pub fn handle_replay(path: &Path, seek_tick: Option<u64>, json_out: bool) -> Result<(), String> {
    let rep = FlightReplay::load_private_local(path).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao(&rep.airport_icao).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap);
    let report = rep.verify_and_replay(&world).map_err(|e| e.to_string())?;
    if let Some(tick) = seek_tick {
        let sought = rep.seek_to_tick(tick, &world).map_err(|e| e.to_string())?;
        println!(
            "Seek tick {}: pos_ned=({:.1}, {:.1}, {:.1}) tas={:.1}kt",
            tick,
            sought.state.pos_ned_m.x,
            sought.state.pos_ned_m.y,
            sought.state.pos_ned_m.z,
            sought.last_telemetry.tas_kt
        );
    }
    if json_out {
        println!("{}", serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Replay verified: aircraft={} airport={} ticks={} ({:.1}s) match={} sha={}",
            rep.aircraft_id,
            rep.airport_icao,
            report.total_ticks,
            report.duration_s,
            report.deterministic_match,
            &report.replayed_final_sha256[..16]
        );
    }
    if !report.deterministic_match {
        return Err("replay hash mismatch".into());
    }
    Ok(())
}

pub fn handle_wb_perf(
    aircraft_id: &str,
    airport_icao: &str,
    temp_offset_c: f64,
    headwind_kt: f64,
    json_out: bool,
) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft_id).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao(airport_icao).map_err(|e| e.to_string())?;
    let wb = WeightBalanceManifest::default_for_aircraft(&spec);
    let frac = spec.fuel.default_fraction;
    let eval = wb.evaluate(
        &spec,
        spec.fuel.left_capacity_kg * frac,
        spec.fuel.right_capacity_kg * frac,
        spec.fuel.aux_capacity_kg * frac,
    );
    let mut atm_state = AtmosphereState::default();
    atm_state.sea_level_temp_offset_k = temp_offset_c;
    let atm = atm_state.sample(ap.elevation_m);
    let perf = compute_performance_card(&spec, eval.total_mass_kg, &atm, headwind_kt, 0.0);
    let livs = liveries_for_aircraft(&spec);

    if json_out {
        let obj = serde_json::json!({
            "aircraft_id": spec.id,
            "airport_icao": ap.icao,
            "weight_balance": eval,
            "performance": perf,
            "default_livery": livs.first(),
        });
        println!("{}", serde_json::to_string_pretty(&obj).map_err(|e| e.to_string())?);
    } else {
        println!("Weight & Balance for {} @ {}:", spec.display_name, ap.icao);
        println!(
            "  Mass: {:.1} kg (ZFW {:.1} kg, Fuel {:.1} kg) | CG: {:.3} m ({:.1}% MAC) | Legal: {}",
            eval.total_mass_kg, eval.zero_fuel_mass_kg, eval.fuel_mass_kg, eval.cg_longitudinal_m, eval.cg_percent_mac, eval.flight_legal
        );
        println!(
            "  DA: {:.0} ft | VR={:.0}kt VX={:.0}kt VY={:.0}kt VREF={:.0}kt | T/O Roll={:.0}m (50ft {:.0}m) | LDG={:.0}m | ROC={:.0}fpm",
            perf.density_altitude_ft,
            perf.vr_corrected_kt,
            perf.vx_corrected_kt,
            perf.vy_corrected_kt,
            perf.approach_vref_kt,
            perf.takeoff_ground_roll_m,
            perf.takeoff_50ft_distance_m,
            perf.landing_ground_roll_m,
            perf.estimated_roc_fpm
        );
    }
    Ok(())
}

pub fn handle_jsbsim_compare(run_trim: bool, json_out: bool) -> Result<(), String> {
    let report = run_jsbsim_reference_suite();
    let trim_out = if run_trim {
        let sky = get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).map_err(|e| e.to_string())?;
        let mut sim = FlightSimulator::new(sky, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 21)
            .map_err(|e| e.to_string())?;
        Some(solve_steady_trim(&mut sim, 1200.0, 96.0))
    } else {
        None
    };
    if json_out {
        let payload = serde_json::json!({ "jsbsim_reference": report, "trim_check": trim_out });
        println!("{}", serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?);
    } else {
        println!(
            "JSBSim Differential Reference ({}, dt={:.5}s): all_passed={}",
            report.jsbsim_reference_version, report.fixed_dt_s, report.all_passed
        );
        for c in &report.cases {
            println!(
                "  {:<28} {:<16} exp={:>8.3} obs={:>8.3} err={:>7.4} <= tol={:.3} [{}]",
                c.case_id,
                c.aircraft_id,
                c.expected_value,
                c.observed_value,
                c.abs_error,
                c.tolerance,
                if c.passed { "PASS" } else { "FAIL" }
            );
        }
        if let Some(tr) = &trim_out {
            println!(
                "  Cruise trim check (WD172): converged={} IAS={:.1}kt ALT={:.0}ft VSI={:+.0}fpm elev={:+.3}",
                tr.converged, tr.settled_ias_kt, tr.settled_alt_ft, tr.settled_vsi_fpm, tr.elevator_trim
            );
        }
    }
    if !report.all_passed {
        return Err("JSBSim reference suite failed".into());
    }
    Ok(())
}

pub fn parse_weather_preset(name: &str) -> Result<WeatherPreset, String> {
    match name.to_ascii_lowercase().as_str() {
        "clear" => Ok(WeatherPreset::Clear),
        "scattered" | "scattered_clouds" => Ok(WeatherPreset::ScatteredClouds),
        "overcast" => Ok(WeatherPreset::Overcast),
        "crosswind" | "crosswind_gusts" => Ok(WeatherPreset::CrosswindGusts),
        "rain" | "rain_mist" => Ok(WeatherPreset::RainMist),
        "alpine" | "alpine_turbulence" => Ok(WeatherPreset::AlpineTurbulence),
        other => Err(format!("unknown weather preset '{}'", other)),
    }
}

pub fn list_fleet_summary() -> Vec<(String, String, f64)> {
    all_aircraft()
        .into_iter()
        .map(|s| (s.id, s.display_name, s.mass.max_takeoff_mass_kg))
        .collect()
}

pub fn default_artifacts_dir() -> PathBuf {
    PathBuf::from("artifacts")
}
