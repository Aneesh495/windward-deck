use wd_aircraft::all_aircraft;
use wd_dynamics_bench::*;

#[test]
fn polar_sweeps_rotor_ceilings_and_poh_calibrations_all_pass() {
    let checks = run_fleet_poh_calibration();
    assert!(!checks.is_empty());
    for c in &checks {
        assert!(c.passed, "POH calibration check failed: {:?}", c);
    }

    for spec in all_aircraft() {
        if !spec.family.is_rotorcraft() {
            let rep = extract_fixed_wing_polar(&spec, spec.mass.max_takeoff_mass_kg);
            assert!(rep.max_ld_clean > 7.5);
            let svg = render_polar_svg(&rep);
            assert!(svg.contains("<polyline"));
        } else {
            let sw = sweep_rotorcraft_envelope(&spec, spec.mass.max_takeoff_mass_kg).unwrap();
            assert!(sw.max_ige_ceiling_ft >= 8000.0);
        }
        let stab = evaluate_stability_and_trim_envelope(&spec, spec.mass.max_takeoff_mass_kg, 5000.0);
        assert!(stab.longitudinally_stable, "{} failed longitudinal static stability", spec.id);
        assert!(stab.directionally_stable, "{} failed directional stability", spec.id);
        assert!(stab.nominal_crosswind_authority_kt >= 8.0);
    }
}
