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
}
