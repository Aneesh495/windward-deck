use wd_aircraft::get_aircraft_by_id;
use wd_math::{AtmosphereState, GeoPoint, WindField};
use wd_sim::{ControlInputs, FlatTerrain, FlightSimulator, SimProfile};
use wd_telemetry::*;

#[test]
fn fdr_acmi_gdl90_and_phase_analyzer_produce_valid_outputs() {
    let spec = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 1).unwrap();
    let terrain = FlatTerrain { elevation_m: 100.0 };
    sim.place_in_flight(0.0, 0.0, 800.0, 90.0, 2.5, 0.0, 48.0, false);

    let mut fdr = FlightDataRecorder::new("wd172_skycrest", GeoPoint::new(47.9063, -122.2816, 184.7).unwrap(), 10.0);
    let inp = ControlInputs { throttle: 0.85, ..Default::default() };
    for _ in 0..(120 * 4) {
        sim.step_fixed(&inp, &terrain).unwrap();
        fdr.record(&sim.state, &sim.last_telemetry);
    }
    assert!(fdr.samples.len() >= 35);
    let csv = fdr.to_csv();
    assert!(csv.contains("sim_time_s,lat_deg,lon_deg"));

    let acmi = export_tacview_acmi(&fdr, "Windward Test Flight");
    assert!(acmi.starts_with("FileType=text/acmi/tacview"));
    assert!(acmi.contains("101,T="));

    let pkt = encode_ownship_report(&fdr.samples[0], 0xAABBCC);
    assert_eq!(pkt.first().copied(), Some(0x7E));
    assert_eq!(pkt.last().copied(), Some(0x7E));
    let hb = encode_heartbeat(43200);
    assert!(hb.len() >= 10);

    let sum = summarize_fdr(&fdr.samples);
    assert!(sum.total_duration_s >= 3.5);
    assert!(sum.total_fuel_burned_kg > 0.0);

    let prof = profile_fdr_energy_envelope(&fdr);
    assert!(prof.peak_specific_energy_m > 800.0);
    let kml = export_fdr_kml(&fdr, "Test Sortie");
    assert!(kml.contains("<LineString>") && kml.contains("<coordinates>"));
}
