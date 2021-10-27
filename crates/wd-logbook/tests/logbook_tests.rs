use wd_aircraft::AircraftFamily;
use wd_logbook::*;
use wd_sim::SimTelemetry;

#[test]
fn pilot_logbook_hash_chain_currency_and_acs_checkride_examiner_work() {
    let mut lb = PilotLogbook::new("Capt. Skycrest", "ATP-2026-WD");
    lb.append_flight("wd172_skycrest", AircraftFamily::Trainer, "KPAE", "KASE", 3600.0, false, 2, 12.0, None, "Crosswind XC");
    lb.append_flight("wd412_alpine", AircraftFamily::UtilityRotorcraft, "KASE", "CO88", 1800.0, true, 2, 10.0, Some("L08"), "Night hover ops");
    lb.append_flight("wd750_meridian", AircraftFamily::RegionalJet, "KSQL", "KACK", 5400.0, true, 3, 18.0, None, "IFR jet leg");
    assert!(lb.verify_hash_chain().is_ok());

    let tot = lb.totals();
    assert!((tot.total_hours - 3.0).abs() < 1e-4);
    assert_eq!(tot.total_landings, 3);
    let cur = evaluate_pilot_currency(&lb);
    assert!(cur.day_passenger_current);
    assert!(cur.ifr_approach_current);
    assert!(cur.rotorcraft_checked);
    assert!(cur.alpine_endorsement);

    // Tamper detection check
    let mut tampered = lb.clone();
    tampered.entries[1].duration_hours = 999.0;
    assert!(tampered.verify_hash_chain().is_err());

    // ACS Checkride examiner test
    let mut exam = CheckrideExaminer::new(AcsToleranceSpec::private_steep_turn(3500.0, 100.0));
    let mut tel = SimTelemetry::default_zeroed();
    tel.altitude_msl_ft = 3525.0;
    tel.ias_kt = 101.0;
    tel.roll_deg = 44.5;
    for _ in 0..100 {
        exam.observe(&tel);
    }
    let rep = exam.finalize();
    assert!(rep.passed);

    let qual = evaluate_pilot_qualifications(&lb);
    assert!(qual.chain_verified);
    assert!(qual.earned_count >= 5);
}

trait ZeroHelper {
    fn default_zeroed() -> Self;
}
impl ZeroHelper for SimTelemetry {
    fn default_zeroed() -> Self {
        wd_sim::FlightSimulator::new(
            wd_aircraft::get_aircraft_by_id("wd172_skycrest").unwrap(),
            wd_sim::SimProfile::Assisted,
            wd_math::AtmosphereState::default(),
            wd_math::WindField::default(),
            1,
        )
        .unwrap()
        .last_telemetry
    }
}
