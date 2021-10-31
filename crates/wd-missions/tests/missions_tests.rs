use std::collections::HashSet;
use wd_missions::*;

#[test]
fn all_24_missions_validate_and_cover_6_families_and_3_rotary_lessons() {
    let missions = all_missions();
    assert!(missions.len() >= 24);
    let mut families = HashSet::new();
    let mut regions = HashSet::new();
    let mut rotary_lessons = Vec::new();

    for m in &missions {
        m.validate().expect("mission gates must sit safely above terrain");
        families.insert(m.aircraft_id);
        let ap = wd_scenery::get_airport_by_icao(&m.airport_icao).unwrap();
        regions.insert(ap.region);
        if m.category == MissionCategory::RotaryWingLesson {
            rotary_lessons.push(m);
        }
    }
    assert_eq!(families.len(), 6, "must cover all 6 aircraft families");
    assert_eq!(regions.len(), 6, "must cover all 6 regions");
    assert_eq!(rotary_lessons.len(), 3, "must include 3 true rotary-wing lessons");
}

#[test]
fn all_24_authored_missions_complete_via_autopilot_and_replay() {
    let missions = all_missions();
    let mut failures = Vec::new();
    for m in missions {
        let id = m.id.clone();
        let (outcome, replay) = AutoFlightPilot::fly_mission(m).expect("mission run must succeed");
        if !outcome.passed {
            failures.push(format!(
                "{} failed: {:?} (gates={}/{}, air={:.1}s, hover={:.1}s, sink={:.2}, crash={:?})",
                id,
                outcome.failure_reason,
                outcome.gates_cleared,
                outcome.total_gates,
                outcome.airborne_duration_s,
                outcome.hover_hold_s,
                outcome.max_touchdown_sink_mps,
                outcome.crash_reason
            ));
            continue;
        }
        let terrain = wd_scenery::SceneryWorld::for_airport(
            wd_scenery::get_airport_by_icao(&outcome.airport_icao).unwrap(),
        );
        let rep = replay.verify_and_replay(&terrain).unwrap();
        if !rep.deterministic_match {
            failures.push(format!("{} replay mismatch", id));
        }
    }
    assert!(failures.is_empty(), "failures:\n{}", failures.join("\n"));
}

#[test]
fn interrupted_mission_checkpoint_and_restore_completes_identically() {
    let m = get_mission_by_id("L01_trainer_first_takeoff").unwrap();
    let mut runner = MissionRunner::start(m.clone()).unwrap();
    for _ in 0..1200 {
        let inputs = AutoFlightPilot::compute_mission_inputs(&runner);
        runner.step(&inputs).unwrap();
    }
    let tmp_dir = std::env::temp_dir().join("wd_ckpt_test");
    let ckpt_path = tmp_dir.join("l01.ckpt.json");
    let ckpt = runner.save_checkpoint();
    ckpt.save_atomic(&ckpt_path).unwrap();

    let loaded = MissionCheckpoint::load_verified(&ckpt_path).unwrap();
    let mut restored = MissionRunner::restore_checkpoint(&loaded, m).unwrap();
    for _ in 0..9600 {
        let inputs = AutoFlightPilot::compute_mission_inputs(&restored);
        restored.step(&inputs).unwrap();
        if restored.is_complete() {
            break;
        }
    }
    let out = restored.evaluate_outcome();
    assert!(out.passed, "restored mission failed: {:?}", out.failure_reason);
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn required_demonstrations_fixed_wing_stand_and_helicopter_hover_pass() {
    let (fw_out, fw_rep) = run_demonstration_fixed_wing_crosswind().unwrap();
    assert!(fw_out.passed, "parking stand demo failed: {:?} (gates={}/{}, air={:.1}s, sink={:.2}, crash={:?})", fw_out.failure_reason, fw_out.gates_cleared, fw_out.total_gates, fw_out.airborne_duration_s, fw_out.max_touchdown_sink_mps, fw_out.crash_reason);
    let kpae = wd_scenery::SceneryWorld::for_airport(wd_scenery::get_airport_by_icao("KPAE").unwrap());
    assert!(fw_rep.verify_and_replay(&kpae).unwrap().deterministic_match);

    let (rw_out, rw_rep) = run_demonstration_helicopter_hover().unwrap();
    assert!(rw_out.passed, "helicopter hover demo failed: {:?}", rw_out.failure_reason);
    let co88 = wd_scenery::SceneryWorld::for_airport(wd_scenery::get_airport_by_icao("CO88").unwrap());
    assert!(rw_rep.verify_and_replay(&co88).unwrap().deterministic_match);
}

#[test]
fn flight_debrief_tracker_grades_stabilized_mission() {
    let m = get_mission_by_id("L01_trainer_first_takeoff").unwrap();
    let mut runner = MissionRunner::start(m.clone()).unwrap();
    let mut tracker = FlightDebriefTracker::new();
    for _ in 0..9600 {
        let inputs = AutoFlightPilot::compute_mission_inputs(&runner);
        runner.step(&inputs).unwrap();
        tracker.observe(&runner.sim.last_telemetry, wd_sim::FIXED_SIM_DT);
        if runner.is_complete() {
            break;
        }
    }
    let outcome = runner.evaluate_outcome();
    assert!(outcome.passed);
    let debrief = tracker.finalize(&runner.sim.spec, &outcome);
    assert_eq!(debrief.mission_id, "L01_trainer_first_takeoff");
    assert!(matches!(debrief.overall_grade.as_str(), "A+" | "A" | "B"));
    assert!(debrief.fuel_burned_kg > 0.0);

    let custom_fw = build_custom_circuit_mission(&CustomSortieRequest::default()).unwrap();
    assert_eq!(custom_fw.gates.len(), 4);
    let custom_heli = build_custom_circuit_mission(&CustomSortieRequest {
        aircraft_id: wd_aircraft::ShippedAircraftId::Wd412Alpine,
        departure_icao: "CO88".into(),
        ..CustomSortieRequest::default()
    })
    .unwrap();
    assert_eq!(custom_heli.gates.len(), 3);
}
