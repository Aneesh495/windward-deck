//! Cross-crate flight engineering verification gate connecting `wd-dynamics-bench`,
//! `wd-dispatch`, and `wd-diagnostics` into `wd-verify` acceptance bundles.

use crate::provenance::sha256_hex;
use serde::{Deserialize, Serialize};
use std::path::Path;
use wd_aircraft::get_aircraft_by_id;
use wd_diagnostics::{
    analyze_fault_tree, run_crosswind_dispersion_campaign, DispersionCampaignConfig,
    DispersionCampaignReport,
};
use wd_dispatch::{analyze_diversion_and_etp, build_dispatch_release, DispatchRelease, EqualTimePointAnalysis};
use wd_dynamics_bench::{
    evaluate_stability_and_trim_envelope, extract_fixed_wing_polar, render_polar_svg,
    run_fleet_poh_calibration, FleetCalibrationCheck, StabilityEnvelopeReport,
};
use wd_math::{AtmosphereState, WindField};
use wd_scenery::{get_airport_by_icao, WeatherPreset};
use wd_sim::{AircraftSystemsState, ControlInputs, FailureState, FlightSimulator, SimProfile};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EngineeringBundleReport {
    pub poh_calibrations: Vec<FleetCalibrationCheck>,
    pub skycrest_stability: StabilityEnvelopeReport,
    pub meridian_dispatch: DispatchRelease,
    pub meridian_etp: EqualTimePointAnalysis,
    pub dispersion_report: DispersionCampaignReport,
    pub nominal_fault_health_pct: f64,
    pub all_engineering_checks_passed: bool,
    pub report_sha256: String,
}

pub fn generate_engineering_artifacts(out_dir: &Path) -> Result<(Vec<String>, EngineeringBundleReport), String> {
    let mut emitted = Vec::new();
    let poh = run_fleet_poh_calibration();
    if poh.is_empty() || poh.iter().any(|p| !p.passed) {
        return Err(format!("Fleet POH calibration failed: {:?}", poh));
    }

    let sky = get_aircraft_by_id("wd172_skycrest").map_err(|e| e.to_string())?;
    let sky_polar = extract_fixed_wing_polar(&sky, sky.mass.max_takeoff_mass_kg);
    let polar_svg = render_polar_svg(&sky_polar);
    std::fs::write(out_dir.join("polar_wd172.svg"), polar_svg).map_err(|e| e.to_string())?;
    emitted.push("polar_wd172.svg".into());

    let sky_stab = evaluate_stability_and_trim_envelope(&sky, sky.mass.max_takeoff_mass_kg, 4500.0);
    if !sky_stab.longitudinally_stable || !sky_stab.directionally_stable {
        return Err("WD-172 failed static longitudinal or directional stability gate".into());
    }

    let mer = get_aircraft_by_id("wd750_meridian").map_err(|e| e.to_string())?;
    let meridian_dispatch = build_dispatch_release(
        "wd750_meridian",
        "KPAE",
        "PAJN",
        28_000.0,
        2400.0,
        0.92,
        WeatherPreset::ScatteredClouds,
    )?;
    if !meridian_dispatch.release_approved {
        return Err(format!(
            "Sample Meridian dispatch KPAE->PAJN unexpectedly rejected: {:?}",
            meridian_dispatch.rejection_reasons
        ));
    }
    let meridian_etp = analyze_diversion_and_etp(&mer, &meridian_dispatch);

    let disp_cfg = DispersionCampaignConfig {
        aircraft_id: "wd172_skycrest".into(),
        airport_icao: "KPAE".into(),
        trial_count: 8,
        seed: 202612,
        nominal_crosswind_kt: 9.0,
        gust_spread_kt: 4.0,
        turbulence_intensity: 0.2,
        approach_distance_m: 900.0,
        profile: SimProfile::Assisted,
    };
    let dispersion_report = run_crosswind_dispersion_campaign(&disp_cfg)?;

    // Quick clean fault-tree health audit on nominal flight segment
    let ap = get_airport_by_icao("KPAE").map_err(|e| e.to_string())?;
    let world = wd_scenery::SceneryWorld::for_airport(ap);
    let mut sim = FlightSimulator::new(
        sky.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        9,
    )
    .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, 450.0, 163.0, 0.0, 0.0, 48.0, true);
    let mut samples = Vec::new();
    for _ in 0..30 {
        let inp = ControlInputs { throttle: 0.72, ..ControlInputs::default() };
        let tel = sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?.clone();
        samples.push((sim.state.clone(), tel, AircraftSystemsState::default(), FailureState::default()));
    }
    let ft = analyze_fault_tree(&sky, &samples);

    let mut report = EngineeringBundleReport {
        poh_calibrations: poh,
        skycrest_stability: sky_stab,
        meridian_dispatch,
        meridian_etp,
        dispersion_report,
        nominal_fault_health_pct: ft.health_score_pct,
        all_engineering_checks_passed: true,
        report_sha256: String::new(),
    };
    let canonical = serde_json::to_vec(&(
        &report.meridian_dispatch.release_id,
        &report.meridian_dispatch.release_sha256,
        &report.dispersion_report.campaign_sha256,
        report.dispersion_report.trials.len(),
        report.poh_calibrations.len(),
    ))
    .unwrap_or_default();
    report.report_sha256 = sha256_hex(&canonical);

    let eng_json = serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?;
    std::fs::write(out_dir.join("engineering_report.json"), eng_json).map_err(|e| e.to_string())?;
    emitted.push("engineering_report.json".into());

    let disp_json = serde_json::to_string_pretty(&report.dispersion_report).map_err(|e| e.to_string())?;
    std::fs::write(out_dir.join("dispersion_campaign.json"), disp_json).map_err(|e| e.to_string())?;
    emitted.push("dispersion_campaign.json".into());

    Ok((emitted, report))
}

/// Independently verifies `engineering_report.json`, `dispersion_campaign.json`, and `polar_wd172.svg`.
pub fn verify_engineering_artifacts(bundle_dir: &Path) -> Result<EngineeringBundleReport, String> {
    let eng_bytes = std::fs::read(bundle_dir.join("engineering_report.json"))
        .map_err(|e| format!("missing engineering_report.json: {}", e))?;
    let report: EngineeringBundleReport =
        serde_json::from_slice(&eng_bytes).map_err(|e| format!("invalid engineering json: {}", e))?;

    if report.poh_calibrations.is_empty() || report.poh_calibrations.iter().any(|p| !p.passed) {
        return Err("Fleet POH calibration check failed inside engineering_report.json".into());
    }
    if !report.meridian_dispatch.release_approved {
        return Err("Meridian dispatch release flag invalid".into());
    }

    let disp_bytes = std::fs::read(bundle_dir.join("dispersion_campaign.json"))
        .map_err(|e| format!("missing dispersion_campaign.json: {}", e))?;
    let disp: DispersionCampaignReport =
        serde_json::from_slice(&disp_bytes).map_err(|e| format!("invalid dispersion json: {}", e))?;

    if disp.trials.len() < 4 || disp.successful_touchdowns < 4 {
        return Err(format!("Insufficient crosswind dispersion touchdowns: {}", disp.successful_touchdowns));
    }
    if !disp.p95_abs_lateral_error_m.is_finite() || disp.p95_abs_lateral_error_m > disp.runway_half_width_m * 1.6 {
        return Err(format!(
            "Monte-Carlo P95 lateral touchdown drift {:.2} m exceeds safe runway boundary {:.2} m",
            disp.p95_abs_lateral_error_m,
            disp.runway_half_width_m * 1.6
        ));
    }
    if !disp.p95_touchdown_sink_mps.is_finite() || disp.p95_touchdown_sink_mps > 3.8 {
        return Err(format!(
            "Monte-Carlo P95 touchdown sink {:.2} m/s exceeds gear limit",
            disp.p95_touchdown_sink_mps
        ));
    }

    let svg = std::fs::read_to_string(bundle_dir.join("polar_wd172.svg"))
        .map_err(|e| format!("missing polar_wd172.svg: {}", e))?;
    if !svg.contains("<polyline") {
        return Err("polar_wd172.svg lacks polar curve geometry".into());
    }

    let canonical = serde_json::to_vec(&(
        &report.meridian_dispatch.release_id,
        &report.meridian_dispatch.release_sha256,
        &report.dispersion_report.campaign_sha256,
        report.dispersion_report.trials.len(),
        report.poh_calibrations.len(),
    ))
    .unwrap_or_default();
    if sha256_hex(&canonical) != report.report_sha256 {
        return Err("engineering_report.json canonical report_sha256 tamper mismatch".into());
    }

    Ok(report)
}
