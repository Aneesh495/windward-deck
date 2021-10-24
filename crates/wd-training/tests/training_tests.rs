use wd_missions::CampaignProgress;
use wd_training::*;

#[test]
fn syllabus_progression_cfi_coach_and_emergency_drills_all_succeed() {
    let mut prog = CampaignProgress::new();
    let s0 = evaluate_student_syllabus(&prog);
    assert_eq!(s0.unlocked_modules, vec!["MOD_PPL_BASIC".to_string()]);
    assert!(!s0.graduation_ready);

    prog.record_attempt("L01_trainer_first_takeoff", true, 90, 45.0);
    prog.record_attempt("L02_trainer_crosswind_landing", true, 88, 52.0);
    let s1 = evaluate_student_syllabus(&prog);
    assert!(s1.completed_modules.contains(&"MOD_PPL_BASIC".to_string()));
    assert!(s1.unlocked_modules.contains(&"MOD_TURBINE_MTN".to_string()));

    for drill in [
        EmergencyDrillKind::PistonEngineOutGlide,
        EmergencyDrillKind::HelicopterAutorotationRecovery,
        EmergencyDrillKind::ApproachMicroburstEscape,
        EmergencyDrillKind::PitotBlockagePartialPanel,
    ] {
        let out = run_emergency_drill(drill).unwrap();
        assert!(out.survived, "emergency drill {:?} failed: {:?}", drill, out);
    }

    let mut sim_tel = Vec::new();
    let base = wd_sim::FlightSimulator::new(
        wd_aircraft::get_aircraft_by_id("wd172_skycrest").unwrap(),
        wd_sim::SimProfile::Assisted,
        wd_math::AtmosphereState::default(),
        wd_math::WindField::default(),
        1,
    )
    .unwrap();
    let mut t = base.last_telemetry.clone();
    t.altitude_msl_ft = 4520.0;
    t.ias_kt = 96.0;
    t.roll_deg = 44.5;
    t.heading_true_deg = 182.0;
    for _ in 0..20 {
        sim_tel.push(t.clone());
    }
    let grade = grade_checkride_maneuver(CheckrideManeuverKind::SteepTurn45Deg, 4500.0, 95.0, 180.0, &sim_tel);
    assert!(grade.passed, "ACS grade failed: {:?}", grade);
}
