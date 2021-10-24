//! Engineering, dispatch, polar extraction, Monte-Carlo dispersion, and fault-tree CLI handlers.

use std::path::Path;
use wd_aircraft::get_aircraft_by_id;
use wd_diagnostics::{
    accumulate_structural_fatigue, analyze_fault_tree, run_crosswind_dispersion_campaign,
    DispersionCampaignConfig,
};
use wd_dispatch::{analyze_diversion_and_etp, build_dispatch_release, format_icao_fpl};
use wd_dynamics_bench::{
    evaluate_stability_and_trim_envelope, extract_fixed_wing_polar, render_polar_svg,
    run_fleet_poh_calibration, sweep_rotorcraft_envelope,
};
use wd_math::{AtmosphereState, WindField};
use wd_scenery::{get_airport_by_icao, SceneryWorld, WeatherPreset};
use wd_sim::{AircraftSystemsState, ControlInputs, FailureState, FlightSimulator, SimProfile};

pub fn handle_dispatch(
    aircraft: &str,
    dep: &str,
    dst: &str,
    alt_ft: f64,
    payload_kg: f64,
    fuel_frac: f64,
    weather: &str,
    callsign: &str,
    json: bool,
) -> Result<(), String> {
    let wx = parse_wx(weather);
    let release = build_dispatch_release(aircraft, dep, dst, alt_ft, payload_kg, fuel_frac, wx)?;
    let spec = get_aircraft_by_id(aircraft).map_err(|e| e.to_string())?;
    let etp = analyze_diversion_and_etp(&spec, &release);
    let fpl = format_icao_fpl(callsign, &release, "SDG");

    if json {
        let payload = serde_json::json!({
            "release": release,
            "etp_analysis": etp,
            "icao_fpl": fpl,
        });
        println!("{}", serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?);
        return Ok(());
    }

    println!("=== Windward Flight Dispatch Release: {} ===", release.release_id);
    println!(
        "Aircraft: {}  | Route: {} -> {} @ {:.0} ft | Approved: {}",
        release.aircraft_id, release.departure_icao, release.destination_icao, release.cruise_alt_ft, release.release_approved
    );
    println!(
        "Mass: {:.0} kg | Fuel: {:.0} kg | Payload: {:.0} kg | CG legal: {}",
        release.loading.evaluation.total_mass_kg,
        release.loading.evaluation.fuel_mass_kg,
        release.loading.loaded_payload_kg,
        release.loading.evaluation.flight_legal
    );
    println!(
        "Runways: T/O {:.0}m / {:.0}m ({}) | Ldg {:.0}m / {:.0}m ({})",
        release.takeoff_runway_check.required_length_factored_m,
        release.takeoff_runway_check.available_length_m,
        release.takeoff_runway_check.passed,
        release.landing_runway_check.required_length_factored_m,
        release.landing_runway_check.available_length_m,
        release.landing_runway_check.passed
    );
    println!(
        "ETP: {:.0} nm | PSR: {:.0} nm | Alt: {}",
        etp.etp_distance_from_dep_nm,
        etp.psr_distance_from_dep_nm,
        etp.recommended_alternate.as_ref().map(|a| a.icao.as_str()).unwrap_or("NONE")
    );
    if !release.rejection_reasons.is_empty() {
        for r in &release.rejection_reasons {
            println!("REJECT REASON: {}", r);
        }
    }
    println!("ICAO FPL: {}", fpl);
    Ok(())
}

pub fn handle_polars(
    aircraft: &str,
    mass_kg: Option<f64>,
    svg_out: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft).map_err(|e| e.to_string())?;
    let m = mass_kg.unwrap_or(spec.mass.max_takeoff_mass_kg);
    let poh = run_fleet_poh_calibration();
    let stab = evaluate_stability_and_trim_envelope(&spec, m, 5000.0);

    if spec.family.is_rotorcraft() {
        let sw = sweep_rotorcraft_envelope(&spec, m).ok_or("missing rotor spec")?;
        if json {
            let out = serde_json::json!({
                "rotor_sweep": sw,
                "stability": stab,
                "fleet_poh_calibration": poh,
            });
            println!("{}", serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?);
        } else {
            println!(
                "Rotorcraft {} | IGE Ceiling: {:.0} ft | OGE Ceiling: {:.0} ft | Autorot Min Sink: {:.0} fpm @ {:.0} kt",
                spec.id, sw.max_ige_ceiling_ft, sw.max_oge_ceiling_ft, sw.min_sink_fpm, sw.min_sink_ias_kt
            );
        }
        return Ok(());
    }

    let polar = extract_fixed_wing_polar(&spec, m);
    if let Some(p) = svg_out {
        if let Some(parent) = p.parent() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
        std::fs::write(p, render_polar_svg(&polar)).map_err(|e| e.to_string())?;
    }

    if json {
        let out = serde_json::json!({
            "polar": polar,
            "stability": stab,
            "fleet_poh_calibration": poh,
        });
        println!("{}", serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Aircraft {} | Max L/D: {:.2} @ alpha {:.1} deg | Peak RoC: {:.0} fpm @ Vy {:.0} kt | Stable: {} | Max Xwind Auth: {:.1} kt",
            spec.id,
            polar.max_ld_clean,
            polar.best_ld_alpha_deg,
            polar.peak_roc_fpm,
            polar.best_vy_kt,
            stab.longitudinally_stable && stab.directionally_stable,
            stab.nominal_crosswind_authority_kt
        );
    }
    Ok(())
}

pub fn handle_dispersion(
    aircraft: &str,
    airport: &str,
    trials: usize,
    crosswind_kt: f64,
    gust_kt: f64,
    seed: u64,
    json: bool,
) -> Result<(), String> {
    let cfg = DispersionCampaignConfig {
        aircraft_id: aircraft.to_string(),
        airport_icao: airport.to_string(),
        trial_count: trials,
        seed,
        nominal_crosswind_kt: crosswind_kt,
        gust_spread_kt: gust_kt,
        turbulence_intensity: 0.22,
        approach_distance_m: 900.0,
        profile: SimProfile::Assisted,
    };
    let rep = run_crosswind_dispersion_campaign(&cfg)?;

    if json {
        println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Dispersion Campaign: {} @ {} ({} trials) | Safe T/D: {}/{} | P95 Lateral Drift: {:.2} m | P95 Sink: {:.2} m/s | In Runway: {:.1}%",
            rep.config.aircraft_id,
            rep.config.airport_icao,
            rep.trials.len(),
            rep.successful_touchdowns,
            rep.trials.len(),
            rep.p95_abs_lateral_error_m,
            rep.p95_touchdown_sink_mps,
            rep.inside_runway_width_pct
        );
    }
    Ok(())
}

pub fn handle_audit_telemetry(
    aircraft: &str,
    airport: &str,
    duration_s: f64,
    inject_failure: Option<&str>,
    json: bool,
) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao(airport).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap.clone());
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        42,
    )
    .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, ap.elevation_m + 450.0, ap.primary_runway().end_a.heading_true_deg, 0.0, 0.0, 44.0, true);

    let steps = (duration_s.clamp(1.0, 30.0) * 120.0) as usize;
    let mut fault_samples = Vec::with_capacity(steps);
    let mut tels = Vec::with_capacity(steps);

    for i in 0..steps {
        let mut inp = ControlInputs {
            throttle: 0.78,
            collective: 0.56,
            ..ControlInputs::default()
        };
        let mut fail = FailureState::default();
        let mut sys = AircraftSystemsState::default();
        if i >= steps / 2 {
            match inject_failure.unwrap_or("none") {
                "alternator" => fail.alternator_failed = true,
                "icing" => {
                    fail.pitot_blocked = true;
                    sys.pitot_ice_norm = 0.85;
                    sys.airframe_ice_norm = 0.45;
                }
                "governor" => fail.rotor_governor_failed = true,
                _ => {}
            }
            fail.apply_to_inputs(&mut inp);
        }
        let tel = sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?.clone();
        let mut rb = sim.state.clone();
        if fail.alternator_failed {
            rb.bus_volts = 19.9;
        }
        tels.push(tel.clone());
        fault_samples.push((rb, tel, sys, fail));
    }

    let fault_report = analyze_fault_tree(&spec, &fault_samples);
    let fatigue_report = accumulate_structural_fatigue(&spec, &tels);

    if json {
        let out = serde_json::json!({
            "fault_tree": fault_report,
            "structural_fatigue": fatigue_report,
        });
        println!("{}", serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Telemetry Audit: {} | Health: {:.1}% | Chains: {} | Fatigue: {:?} (idx={:.6})",
            spec.id,
            fault_report.health_score_pct,
            fault_report.causal_chains.len(),
            fatigue_report.maintenance_status,
            fatigue_report.total_damage_index
        );
    }
    Ok(())
}

fn parse_wx(name: &str) -> WeatherPreset {
    match name.trim().to_ascii_lowercase().as_str() {
        "scattered_clouds" | "scattered" => WeatherPreset::ScatteredClouds,
        "crosswind_gusts" | "crosswind" => WeatherPreset::CrosswindGusts,
        "rain_mist" | "rain" => WeatherPreset::RainMist,
        "alpine_turbulence" | "alpine" => WeatherPreset::AlpineTurbulence,
        _ => WeatherPreset::Clear,
    }
}
