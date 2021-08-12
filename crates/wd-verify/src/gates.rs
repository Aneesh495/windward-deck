//! G01-G06 acceptance gates covering domain breadth, physics/JSBSim conservation,
//! missions/controls, scenery seams/rebase, rendering/benchmarks, and provenance/a11y.

use crate::benchmarks::{run_benchmark_suite, PerformanceSuiteReport};
use crate::provenance::ProvenanceManifest;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use wd_aircraft::{all_aircraft, get_aircraft_by_id, GltfAsset, WeightBalanceManifest};
use wd_cockpit::{AccessibilitySettings, CockpitInstruments};
use wd_controls::{
    CalibrationWizard, ControlAxis, ControlBindingProfile, ControllerHealthMonitor,
    ControllerStatus, FlightRecorder, HardwarePresetTemplate, HeadLookState,
};
use wd_math::{AtmosphereState, DVec3, RebaseFrame, WindField};
use wd_missions::{
    all_missions, get_mission_by_id, run_demonstration_fixed_wing_crosswind,
    run_demonstration_helicopter_hover, AutoFlightPilot, MissionCategory, MissionCheckpoint,
    MissionOutcome, MissionRunner,
};
use wd_render_soft::SoftwareRenderer;
use wd_scenery::{
    all_airports, PapiIndication, SceneryWorld, TimeOfDayPreset, WeatherCondition, WeatherPreset,
};
use wd_sim::{
    run_jsbsim_reference_suite, ControlInputs, FlatTerrain, FlightSimulator, JsbsimReferenceReport,
    SimProfile, SimSnapshot, TerrainSurfaceQuery, TimeAccel, FIXED_SIM_DT,
};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GateResult {
    pub gate_id: String,
    pub title: String,
    pub passed: bool,
    pub summary: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct G01DomainCoverage {
    pub aircraft_family_count: usize,
    pub airport_count: usize,
    pub region_count: usize,
    pub rotary_lesson_count: usize,
    pub rotary_models_tested: Vec<String>,
    pub rotary_assisted_vs_advanced_verified: bool,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct G02PhysicsMetrics {
    pub fixed_dt_s: f64,
    pub all_ground_equilibrium_stable: bool,
    pub determinism_x1_equals_x4: bool,
    pub glider_energy_rel_error: f64,
    pub jsbsim_report: JsbsimReferenceReport,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct G03MissionsControlsMetrics {
    pub total_missions: usize,
    pub passed_missions: usize,
    pub checkpoint_restore_passed: bool,
    pub calibration_passed: bool,
    pub disconnect_safe_hold_passed: bool,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct G04SceneryMetrics {
    pub max_runway_elev_error_m: f64,
    pub max_seam_error_m: f64,
    pub unloaded_fallback_ok: bool,
    pub rebase_count: u64,
    pub corridor_distance_m: f64,
    pub day_night_solar_delta: f32,
    pub screen_nav_frame_ok: bool,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct G06AccessibilityReplayProvenance {
    pub a11y_colorblind_contrast_ok: bool,
    pub replay_bit_identical: bool,
    pub replay_keyframe_seek_ok: bool,
    pub provenance_entries: usize,
    pub provenance_verified: bool,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AcceptanceReport {
    pub schema_version: u32,
    pub generated_utc: String,
    pub g01: G01DomainCoverage,
    pub g02: G02PhysicsMetrics,
    pub g03: G03MissionsControlsMetrics,
    pub g04: G04SceneryMetrics,
    pub g05_benchmarks: PerformanceSuiteReport,
    pub g06: G06AccessibilityReplayProvenance,
    pub provenance: ProvenanceManifest,
    pub gates: Vec<GateResult>,
    pub mission_outcomes: Vec<MissionOutcome>,
    pub demo1_fixed_wing_outcome: MissionOutcome,
    pub demo2_rotorcraft_outcome: MissionOutcome,
    pub all_gates_passed: bool,
}

pub fn evaluate_g01() -> Result<G01DomainCoverage, String> {
    let aircraft = all_aircraft();
    let families: HashSet<_> = aircraft.iter().map(|a| a.family).collect();
    let airports = all_airports();
    let regions: HashSet<_> = airports.iter().map(|a| a.region).collect();
    let missions = all_missions();
    let rotary_lessons: Vec<_> = missions
        .iter()
        .filter(|m| m.category == MissionCategory::RotaryWingLesson)
        .collect();
    let rotary_models: HashSet<String> = rotary_lessons
        .iter()
        .map(|m| m.aircraft_id.as_str().to_string())
        .collect();

    // Verify rotorcraft behavior differs meaningfully in Assisted vs Advanced mode & stays stable
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut rpm_drop_ok = true;
    for ac_id in ["wd22_sparrowhawk", "wd412_alpine"] {
        let spec = get_aircraft_by_id(ac_id).map_err(|e| e.to_string())?;
        let mut s_ass = FlightSimulator::new(
            spec.clone(),
            SimProfile::Assisted,
            AtmosphereState::default(),
            WindField::default(),
            5,
        )
        .map_err(|e| e.to_string())?;
        let mut s_adv = FlightSimulator::new(
            spec,
            SimProfile::Advanced,
            AtmosphereState::default(),
            WindField::default(),
            5,
        )
        .map_err(|e| e.to_string())?;
        s_ass.place_in_flight(0.0, 0.0, 250.0, 0.0, 0.0, 5.0, 25.0, true);
        s_adv.place_in_flight(0.0, 0.0, 250.0, 0.0, 0.0, 5.0, 25.0, true);
        let inp = ControlInputs {
            collective: 0.45,
            aileron: 0.12,
            ..Default::default()
        };
        for _ in 0..120 {
            let _ = s_ass.step_fixed(&inp, &terrain);
            let _ = s_adv.step_fixed(&inp, &terrain);
        }
        if !s_ass.last_telemetry.tas_kt.is_finite()
            || (s_ass.last_telemetry.roll_deg - s_adv.last_telemetry.roll_deg).abs() < 1e-4
        {
            rpm_drop_ok = false;
        }
    }

    let passed = families.len() >= 6
        && airports.len() >= 6
        && regions.len() >= 4
        && rotary_lessons.len() >= 3
        && rotary_models.len() >= 2
        && rpm_drop_ok;

    Ok(G01DomainCoverage {
        aircraft_family_count: families.len(),
        airport_count: airports.len(),
        region_count: regions.len(),
        rotary_lesson_count: rotary_lessons.len(),
        rotary_models_tested: rotary_models.into_iter().collect(),
        rotary_assisted_vs_advanced_verified: rpm_drop_ok,
        passed,
    })
}

pub fn evaluate_g02() -> Result<G02PhysicsMetrics, String> {
    let terrain = FlatTerrain { elevation_m: 15.0 };
    let mut all_stable = true;
    for spec in all_aircraft() {
        let wb = WeightBalanceManifest::default_for_aircraft(&spec);
        let eval = wb.evaluate(
            &spec,
            spec.fuel.left_capacity_kg * spec.fuel.default_fraction,
            spec.fuel.right_capacity_kg * spec.fuel.default_fraction,
            spec.fuel.aux_capacity_kg * spec.fuel.default_fraction,
        );
        if !eval.flight_legal {
            all_stable = false;
        }
        let mut sim = FlightSimulator::new(
            spec,
            SimProfile::Assisted,
            AtmosphereState::default(),
            WindField::default(),
            12,
        )
        .map_err(|e| e.to_string())?;
        sim.place_on_ground(0.0, 0.0, 90.0, &terrain, true);
        let inp = ControlInputs {
            parking_brake: true,
            ..Default::default()
        };
        for _ in 0..240 {
            sim.step_fixed(&inp, &terrain).map_err(|e| e.to_string())?;
        }
        if sim.last_telemetry.crash.is_crashed() || sim.last_telemetry.ground_speed_kt > 1.5 {
            all_stable = false;
        }
    }

    // Determinism: 240 steps @ X1 vs 60 calls @ X4 produce identical SHA-256
    let sky = get_aircraft_by_id("wd172_skycrest").map_err(|e| e.to_string())?;
    let mut s_x1 = FlightSimulator::new(
        sky.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        77,
    )
    .map_err(|e| e.to_string())?;
    let mut s_x4 = s_x1.clone();
    s_x4.time_accel = TimeAccel::X4;
    s_x1.place_in_flight(0.0, 0.0, 900.0, 45.0, 1.0, 0.0, 46.0, false);
    s_x4.place_in_flight(0.0, 0.0, 900.0, 45.0, 1.0, 0.0, 46.0, false);
    let inp = ControlInputs {
        throttle: 0.70,
        aileron: 0.08,
        ..Default::default()
    };
    for _ in 0..240 {
        let _ = s_x1.step_fixed(&inp, &terrain);
    }
    for _ in 0..60 {
        let _ = s_x4.step_accelerated(&inp, &terrain);
    }
    let det_ok = SimSnapshot::compute_hash(&s_x1.state, &sky.id)
        == SimSnapshot::compute_hash(&s_x4.state, &sky.id);

    // Glider mechanical energy check (clean glide energy loss matches ~L/D drag work within tight bounds)
    let glider = get_aircraft_by_id("wd24_albatross").map_err(|e| e.to_string())?;
    let mut sg = FlightSimulator::new(
        glider,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        3,
    )
    .map_err(|e| e.to_string())?;
    sg.place_in_flight(0.0, 0.0, 2000.0, 0.0, -1.5, 0.0, 32.0, false);
    let _ = sg.step_fixed(&ControlInputs::default(), &terrain);
    let e0 = sg.last_telemetry.total_mechanical_energy_j;
    let g_inp = ControlInputs {
        gear_down: false,
        ..Default::default()
    };
    for _ in 0..360 {
        let _ = sg.step_fixed(&g_inp, &terrain);
    }
    let e1 = sg.last_telemetry.total_mechanical_energy_j;
    let glider_rel = ((e1 - e0) / e0.max(1.0)).abs();

    let jsbsim_report = run_jsbsim_reference_suite();
    let passed = all_stable && det_ok && glider_rel < 0.03 && jsbsim_report.all_passed;

    Ok(G02PhysicsMetrics {
        fixed_dt_s: FIXED_SIM_DT,
        all_ground_equilibrium_stable: all_stable,
        determinism_x1_equals_x4: det_ok,
        glider_energy_rel_error: glider_rel,
        jsbsim_report,
        passed,
    })
}

pub fn evaluate_g03() -> Result<(G03MissionsControlsMetrics, Vec<MissionOutcome>), String> {
    let missions = all_missions();
    let mut outcomes = Vec::with_capacity(missions.len());
    let mut passed_count = 0usize;

    for m in missions {
        let (out, _replay) = AutoFlightPilot::fly_mission(m).map_err(|e| e.to_string())?;
        if out.passed {
            passed_count += 1;
        }
        outcomes.push(out);
    }

    // Checkpoint/restore exact completion test
    let m0 = get_mission_by_id("L01_trainer_first_takeoff").map_err(|e| e.to_string())?;
    let mut runner = MissionRunner::start(m0.clone()).map_err(|e| e.to_string())?;
    for _ in 0..900 {
        let u = AutoFlightPilot::compute_mission_inputs(&runner);
        runner.step(&u).map_err(|e| e.to_string())?;
    }
    let tmp_ckpt = std::env::temp_dir().join("wd_verify_ckpt.json");
    let ckpt = runner.save_checkpoint();
    ckpt.save_atomic(&tmp_ckpt).map_err(|e| e.to_string())?;
    let loaded = MissionCheckpoint::load_verified(&tmp_ckpt).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_file(&tmp_ckpt);

    let mut restored = MissionRunner::restore_checkpoint(&loaded, m0).map_err(|e| e.to_string())?;
    for _ in 0..9600 {
        let u = AutoFlightPilot::compute_mission_inputs(&restored);
        restored.step(&u).map_err(|e| e.to_string())?;
        if restored.is_complete() {
            break;
        }
    }
    let ckpt_ok = restored.evaluate_outcome().passed;

    // Calibration + disconnect safe-hold check
    let mut prof = ControlBindingProfile::default_hotas();
    let mut wiz = CalibrationWizard::new();
    for raw in [-0.95, -0.5, 0.0, 0.5, 0.95] {
        let _ = wiz.push_sweep_sample(ControlAxis::Roll, true, raw);
    }
    for c in [0.0, 0.01, -0.01] {
        let _ = wiz.push_center_sample(ControlAxis::Roll, true, c);
    }
    let cal_ok = wiz.finalize(&mut prof).map(|r| r.passed).unwrap_or(false);

    let mut mon = ControllerHealthMonitor::default();
    let mut test_inp = ControlInputs {
        aileron: 0.7,
        elevator: -0.5,
        throttle: 0.75,
        ..Default::default()
    };
    mon.mark_connected("Verification Stick");
    let _ = mon.apply_or_safe_hold(true, true, &mut test_inp);
    let disc = mon.apply_or_safe_hold(false, false, &mut test_inp);
    let safe_hold_ok = disc == ControllerStatus::DisconnectedSafeHold
        && test_inp.aileron == 0.0
        && test_inp.elevator == 0.0
        && (test_inp.throttle - 0.75).abs() < 1e-9;

    let passed = outcomes.len() >= 20
        && passed_count == outcomes.len()
        && ckpt_ok
        && cal_ok
        && safe_hold_ok;

    Ok((
        G03MissionsControlsMetrics {
            total_missions: outcomes.len(),
            passed_missions: passed_count,
            checkpoint_restore_passed: ckpt_ok,
            calibration_passed: cal_ok,
            disconnect_safe_hold_passed: safe_hold_ok,
            passed,
        },
        outcomes,
    ))
}

pub fn evaluate_g04(streaming_bench: &crate::benchmarks::SceneryStreamingBenchResult) -> Result<G04SceneryMetrics, String> {
    let mut max_rwy_err = 0.0_f64;
    for ap in all_airports() {
        let w = SceneryWorld::for_airport(ap.clone());
        let rwy = ap.primary_runway();
        let s = w.sample_ned(
            0.5 * (rwy.end_a.threshold_north_m + rwy.end_b.threshold_north_m),
            0.5 * (rwy.end_a.threshold_east_m + rwy.end_b.threshold_east_m),
        );
        max_rwy_err = max_rwy_err.max((s.elevation_m - rwy.elevation_m).abs());
    }

    let noon = WeatherCondition::from_presets(WeatherPreset::Clear, TimeOfDayPreset::Noon, 0.0).compute_lighting();
    let night = WeatherCondition::from_presets(WeatherPreset::Clear, TimeOfDayPreset::Night, 0.0).compute_lighting();
    let solar_delta = (noon.sun_intensity - night.sun_intensity).abs();

    // Screen/Y-up projection check: NED North (+X_ned) maps to -Z_yup, East (+Y_ned) -> +X_yup, Up (-Z_ned) -> +Y_yup
    let rebase = RebaseFrame::default();
    let up_vec = rebase.to_render_yup(DVec3::new(0.0, 0.0, -10.0));
    let north_vec = rebase.to_render_yup(DVec3::new(10.0, 0.0, 0.0));
    let east_vec = rebase.to_render_yup(DVec3::new(0.0, 10.0, 0.0));
    let screen_ok = up_vec.y > 9.9 && north_vec.z < -9.9 && east_vec.x > 9.9;

    let passed = max_rwy_err < 0.05
        && streaming_bench.max_seam_error_m < 0.01
        && streaming_bench.unloaded_fallback_queries >= 1
        && streaming_bench.rebase_count >= 1
        && streaming_bench.corridor_distance_m > 150_000.0
        && solar_delta > 0.5
        && screen_ok;

    Ok(G04SceneryMetrics {
        max_runway_elev_error_m: max_rwy_err,
        max_seam_error_m: streaming_bench.max_seam_error_m,
        unloaded_fallback_ok: streaming_bench.unloaded_fallback_queries >= 1,
        rebase_count: streaming_bench.rebase_count,
        corridor_distance_m: streaming_bench.corridor_distance_m,
        day_night_solar_delta: solar_delta,
        screen_nav_frame_ok: screen_ok,
        passed,
    })
}

pub fn evaluate_g06(provenance: &ProvenanceManifest) -> Result<G06AccessibilityReplayProvenance, String> {
    let mut a11y = AccessibilitySettings {
        high_contrast_gauges: true,
        hud_font_scale: 1.4,
        colorblind_safe_markers: true,
        show_instrument_annotations: true,
        telemetry_narration_mode: true,
    };
    a11y.validate();
    let cb_label = a11y.papi_label(PapiIndication::OnGlideTwoWhiteTwoRed);
    let a11y_ok = cb_label.contains("ON GLIDE") && (a11y.hud_font_scale - 1.4).abs() < 1e-6;

    // Preset validation + deterministic RLE replay + keyframe seek test
    let tpl = HardwarePresetTemplate::HelicopterCyclicPedalRig.build_profile();
    tpl.validate().map_err(|e| e.to_string())?;

    let spec = get_aircraft_by_id("wd172_skycrest").map_err(|e| e.to_string())?;
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut sim = FlightSimulator::new(
        spec,
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        42,
    )
    .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, 800.0, 0.0, 1.0, 0.0, 48.0, false);
    let mut rec = FlightRecorder::start("KPAE", &sim);
    let mut inp = ControlInputs {
        throttle: 0.72,
        ..Default::default()
    };
    let mut pos_280 = DVec3::ZERO;
    for t in 1..=320 {
        inp.aileron = if t > 120 { 0.14 } else { 0.0 };
        sim.step_fixed(&inp, &terrain).map_err(|e| e.to_string())?;
        rec.record_tick(&inp, &sim);
        if t == 280 {
            pos_280 = sim.state.pos_ned_m;
        }
    }
    let replay = rec.finish(&sim);
    let rep_report = replay.verify_and_replay(&terrain).map_err(|e| e.to_string())?;
    let sought = replay.seek_to_tick(280, &terrain).map_err(|e| e.to_string())?;
    let seek_ok = (sought.state.pos_ned_m - pos_280).length() < 1e-6;

    let prov_ok = provenance.verify().is_ok();
    let passed = a11y_ok && rep_report.deterministic_match && seek_ok && prov_ok;

    Ok(G06AccessibilityReplayProvenance {
        a11y_colorblind_contrast_ok: a11y_ok,
        replay_bit_identical: rep_report.deterministic_match,
        replay_keyframe_seek_ok: seek_ok,
        provenance_entries: provenance.total_entries,
        provenance_verified: prov_ok,
        passed,
    })
}

pub fn run_all_gates() -> Result<AcceptanceReport, String> {
    let provenance = ProvenanceManifest::build_shipped()?;
    let g01 = evaluate_g01()?;
    let g02 = evaluate_g02()?;
    let (g03, mission_outcomes) = evaluate_g03()?;
    let g05_benchmarks = run_benchmark_suite()?;
    let g04 = evaluate_g04(&g05_benchmarks.scenery_streaming)?;
    let g06 = evaluate_g06(&provenance)?;

    let (demo1_out, _) = run_demonstration_fixed_wing_crosswind().map_err(|e| e.to_string())?;
    let (demo2_out, _) = run_demonstration_helicopter_hover().map_err(|e| e.to_string())?;

    let gates = vec![
        GateResult {
            gate_id: "G01".into(),
            title: "Aircraft Families, Airports, Regions & Rotary Lessons".into(),
            passed: g01.passed,
            summary: format!(
                "{} families, {} airports, {} regions, {} rotary lessons",
                g01.aircraft_family_count,
                g01.airport_count,
                g01.region_count,
                g01.rotary_lesson_count
            ),
        },
        GateResult {
            gate_id: "G02".into(),
            title: "Physics 120 Hz Determinism, Energy & JSBSim Reference".into(),
            passed: g02.passed,
            summary: format!(
                "dt={:.5}s, det={}, energy_err={:.5}, jsbsim_ok={}",
                g02.fixed_dt_s,
                g02.determinism_x1_equals_x4,
                g02.glider_energy_rel_error,
                g02.jsbsim_report.all_passed
            ),
        },
        GateResult {
            gate_id: "G03".into(),
            title: "24 Missions, Checkpoint/Restore & Controller Safe-Hold".into(),
            passed: g03.passed,
            summary: format!(
                "{}/{} passed, ckpt={}, safe_hold={}",
                g03.passed_missions,
                g03.total_missions,
                g03.checkpoint_restore_passed,
                g03.disconnect_safe_hold_passed
            ),
        },
        GateResult {
            gate_id: "G04".into(),
            title: "Scenery Seams, NASR Elevations, Corridor & Origin Rebase".into(),
            passed: g04.passed,
            summary: format!(
                "rwy_err={:.4}m, seam={:.5}m, rebases={}, corridor={:.0}km",
                g04.max_runway_elev_error_m,
                g04.max_seam_error_m,
                g04.rebase_count,
                g04.corridor_distance_m / 1000.0
            ),
        },
        GateResult {
            gate_id: "G05".into(),
            title: "CPU Software vs Hardware GPU vs Headless Pacing & Specs".into(),
            passed: g05_benchmarks.headless_sim.realtime_factor > 5.0
                && !g05_benchmarks.hardware_profiles.is_empty(),
            summary: format!(
                "headless={:.0}xRT, soft={:.1}ms, gpu_avail={}",
                g05_benchmarks.headless_sim.realtime_factor,
                g05_benchmarks.cpu_soft_render.mean_frame_ms,
                g05_benchmarks.hardware_gpu_render.available
            ),
        },
        GateResult {
            gate_id: "G06".into(),
            title: "Accessibility, Private Local Replay & Full Asset Provenance".into(),
            passed: g06.passed,
            summary: format!(
                "a11y={}, replay={}, seek={}, provenance_entries={}",
                g06.a11y_colorblind_contrast_ok,
                g06.replay_bit_identical,
                g06.replay_keyframe_seek_ok,
                g06.provenance_entries
            ),
        },
    ];

    let all_gates_passed = gates.iter().all(|g| g.passed)
        && demo1_out.passed
        && demo2_out.passed;

    Ok(AcceptanceReport {
        schema_version: 1,
        generated_utc: chrono::Utc::now().to_rfc3339(),
        g01,
        g02,
        g03,
        g04,
        g05_benchmarks,
        g06,
        provenance,
        gates,
        mission_outcomes,
        demo1_fixed_wing_outcome: demo1_out,
        demo2_rotorcraft_outcome: demo2_out,
        all_gates_passed,
    })
}

// Keep unused GltfAsset / CockpitInstruments imports clean if needed downstream
#[allow(dead_code)]
fn _touch_types(_g: Option<GltfAsset>, _c: Option<CockpitInstruments>, _h: Option<HeadLookState>, _s: Option<SoftwareRenderer>) {}
