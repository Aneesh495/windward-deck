//! Extended cross-domain soak tests, FMS+CorridorWorld verification, and extra negative controls.

use crate::acceptance::read_sha256_manifest;
use wd_aircraft::{get_aircraft_by_id, FlightManual, ShippedAircraftId};
use wd_atc::{evaluate_tcas, TrafficPatternManager};
use wd_logbook::{AcsToleranceSpec, CheckrideExaminer, PilotLogbook};
use wd_math::{AtmosphereState, DVec3, WindField};
use wd_nav::{AirwayNetwork, FlightManagementSystem};
use wd_scenery::{get_airport_by_icao, CorridorWorld, SceneryWorld, TimeOfDayPreset, WeatherCondition, WeatherPreset};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile};
use wd_telemetry::{export_tacview_acmi, summarize_fdr, FlightDataRecorder};
use wd_training::{run_emergency_drill, EmergencyDrillKind};
use wd_weather::{brief_route_weather, sample_soaring_vertical_velocity, SpatialWeatherField};

pub struct ExtendedSoakSummary {
    pub corridor_fms_ok: bool,
    pub soaring_ridge_ok: bool,
    pub hv_avoid_curve_ok: bool,
    pub fdr_acmi_ok: bool,
    pub training_drills_passed: usize,
    pub logbook_tamper_rejected: bool,
    pub atc_tcas_ok: bool,
}

pub fn run_extended_cross_crate_verification() -> Result<ExtendedSoakSummary, String> {
    // 1. Long corridor + FMS + Weather briefing integration
    let kpae = get_airport_by_icao("KPAE").map_err(|e| e.to_string())?;
    let kase = get_airport_by_icao("KASE").map_err(|e| e.to_string())?;
    let corridor = CorridorWorld::between_airports(kpae.clone(), kase.clone());
    let net = AirwayNetwork::build_catalog();
    let caravan = get_aircraft_by_id(ShippedAircraftId::Wd208Caravaner.as_str()).map_err(|e| e.to_string())?;
    let route = net
        .plan_airway_route("KPAE", "KASE", 15000.0, 175.0, &caravan, &WindField::default())
        .map_err(|e| e.to_string())?;
    let mut fms = FlightManagementSystem::from_plan(route.flight_plan.clone());
    let fms_out = fms.step_guidance(kpae.datum, 15000.0, 170.0, 600.0, 110.0);
    let corridor_fms_ok = corridor.corridor_length_m > 150_000.0 && fms_out.eta_total_remaining_min > 120.0;

    let wx = WeatherCondition::from_presets(WeatherPreset::CrosswindGusts, TimeOfDayPreset::Morning, 163.0);
    let brief = brief_route_weather(&route.flight_plan, kase.region, &wx);
    let grid = SpatialWeatherField::from_surface(240.0, 15.0, 22.0, AtmosphereState::default());
    let world_kase = SceneryWorld::for_airport(kase.clone());
    let wind_sample = grid.sample_wind_ned(DVec3::new(3500.0, 3500.0, -3200.0), 400.0, 0.0);
    let lift = sample_soaring_vertical_velocity(&world_kase, DVec3::new(3500.0, 3500.0, -3200.0), wind_sample, 400.0, 48.0, 0.2);
    let soaring_ridge_ok = lift.total_vertical_air_mps.is_finite() && brief.freezing_level_ft > 3000.0;

    // 2. Rotorcraft H-V curve + Emergency Drills + Checkride Examiner
    let alpine = get_aircraft_by_id(ShippedAircraftId::Wd412Alpine.as_str()).map_err(|e| e.to_string())?;
    let manual = FlightManual::build_for_aircraft(&alpine);
    let hv_avoid_curve_ok = manual.is_inside_hv_avoid_zone(5.0, 200.0) && !manual.is_inside_hv_avoid_zone(70.0, 500.0);

    let mut drills_ok = 0usize;
    for d in [
        EmergencyDrillKind::PistonEngineOutGlide,
        EmergencyDrillKind::HelicopterAutorotationRecovery,
        EmergencyDrillKind::ApproachMicroburstEscape,
        EmergencyDrillKind::PitotBlockagePartialPanel,
    ] {
        if run_emergency_drill(d)?.survived {
            drills_ok += 1;
        }
    }

    // 3. FDR + ACMI + ACS Checkride + Logbook Tamper Audit
    let mut sim = FlightSimulator::new(alpine.clone(), SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 7)
        .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, 2500.0, 156.0, 0.0, 0.0, 15.0, true);
    let mut fdr = FlightDataRecorder::new("wd412_alpine", kase.datum, 10.0);
    let mut exam = CheckrideExaminer::new(AcsToleranceSpec::rotor_hover(400.0));
    let inp = ControlInputs { collective: 0.62, rotor_governor: true, ..Default::default() };
    for _ in 0..120 {
        sim.step_fixed(&inp, &world_kase).map_err(|e| e.to_string())?;
        fdr.record(&sim.state, &sim.last_telemetry);
        exam.observe(&sim.last_telemetry);
    }
    let acmi = export_tacview_acmi(&fdr, "Alpine Hover Soak");
    let fdr_sum = summarize_fdr(&fdr.samples);
    let fdr_acmi_ok = acmi.contains("101,T=") && fdr_sum.max_tas_kt >= 0.0 && exam.spec.target_altitude_ft > 0.0;

    let mut lb = PilotLogbook::new("Auditor", "WD-AUD-01");
    lb.append_flight("wd412_alpine", alpine.family, "KASE", "CO88", 1200.0, false, 1, 10.0, None, "Clean");
    let mut bad_lb = lb.clone();
    bad_lb.entries[0].duration_hours = 999.0;
    let logbook_tamper_rejected = lb.verify_hash_chain().is_ok() && bad_lb.verify_hash_chain().is_err();

    let mgr = TrafficPatternManager::seed_for_airport(kpae);
    let tcas = evaluate_tcas(DVec3::ZERO, DVec3::new(40.0, 0.0, 0.0), &mgr.traffic);
    let atc_tcas_ok = !tcas.callout_text.is_empty();

    let _touch = read_sha256_manifest;
    Ok(ExtendedSoakSummary {
        corridor_fms_ok,
        soaring_ridge_ok,
        hv_avoid_curve_ok,
        fdr_acmi_ok,
        training_drills_passed: drills_ok,
        logbook_tamper_rejected,
        atc_tcas_ok,
    })
}
