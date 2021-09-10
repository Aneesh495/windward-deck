use wd_aircraft::get_aircraft_by_id;
use wd_math::WindField;
use wd_nav::*;

#[test]
fn sid_star_msa_and_fms_sequencer_work_across_all_nine_airports() {
    let msas = build_all_airport_msas().unwrap();
    assert_eq!(msas.len(), 9);
    // Mountainous KASE should have noticeably higher MSA than coastal KACK
    let kase_msa = msas.iter().find(|m| m.airport_icao == "KASE").unwrap();
    let kack_msa = msas.iter().find(|m| m.airport_icao == "KACK").unwrap();
    assert!(kase_msa.ne_000_090_ft > kack_msa.ne_000_090_ft + 4000.0);

    for msa in &msas {
        let procs = terminal_procedures_for_airport(&msa.airport_icao).unwrap();
        assert_eq!(procs.len(), 3);
    }

    let net = AirwayNetwork::build_catalog();
    let ac = get_aircraft_by_id("wd750_meridian").unwrap();
    let route = net
        .plan_airway_route("KPAE", "KSQL", 24000.0, 380.0, &ac, &WindField::default())
        .unwrap();
    let mut fms = FlightManagementSystem::from_plan(route.flight_plan);
    let first_leg = fms.plan.legs[0].from.position;
    let out = fms.step_guidance(first_leg, 24000.0, 220.0, 1200.0, 380.0);
    // KPAE and PAE VOR are collocated (<0.45 nm), so FMS immediately sequences leg 0 -> leg 1
    assert_eq!(out.active_leg_index, 1);
    assert!(out.eta_total_remaining_min > 60.0);
    assert!(out.top_of_descent_dist_nm > 60.0);
}
