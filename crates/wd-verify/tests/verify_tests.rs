use wd_verify::{
    generate_acceptance_bundle, run_negative_controls_suite, verify_acceptance_bundle,
};

#[test]
fn full_g01_g06_acceptance_bundle_independent_verifier_and_six_negative_controls() {
    let base = std::env::temp_dir().join("wd_verify_e2e_test");
    let bundle_dir = base.join("bundle");
    let neg_dir = base.join("neg_controls");
    let _ = std::fs::remove_dir_all(&base);

    let bundle = generate_acceptance_bundle(&bundle_dir).expect("acceptance bundle generation failed");
    assert!(
        bundle.report.all_gates_passed,
        "Not all gates passed: {:?}",
        bundle.report.gates
    );
    assert!(bundle.artifact_files.iter().any(|f| f == "demo1_soft.png"));
    assert!(bundle.artifact_files.iter().any(|f| f == "demo2_soft.png"));

    let audit = verify_acceptance_bundle(&bundle_dir).expect("clean bundle verification failed");
    assert!(audit.all_checks_passed);
    assert!(audit.demo1_displacement_m > 1000.0);
    assert!(audit.demo2_hover_hold_s >= 4.0);

    let neg = run_negative_controls_suite(&bundle_dir, &neg_dir)
        .expect("negative controls execution failed");
    assert_eq!(neg.total_controls, 6);
    assert!(
        neg.all_rejected,
        "Expected all 6 semantic negative controls to be rejected: {:?}",
        neg.results
    );

    let _ = std::fs::remove_dir_all(&base);
}
