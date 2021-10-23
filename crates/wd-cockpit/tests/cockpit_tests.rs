use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_cockpit::*;
use wd_controls::{ControllerStatus, HeadLookState};
use wd_math::{AtmosphereState, RebaseFrame, WindField};
use wd_scenery::PapiIndication;
use wd_sim::{ControlInputs, FlatTerrain, FlightSimulator, SimProfile};

#[test]
fn cockpit_instruments_checklist_and_camera_update_cleanly() {
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd22Sparrowhawk.as_str()).unwrap();
    let terrain = FlatTerrain { elevation_m: 0.0 };
    let mut sim = FlightSimulator::new(
        spec.clone(),
        SimProfile::Assisted,
        AtmosphereState::default(),
        WindField::default(),
        1,
    )
    .unwrap();
    sim.place_on_ground(0.0, 0.0, 163.0, &terrain, true);
    let mut inputs = ControlInputs::default();
    inputs.parking_brake = true;
    let tel = sim.step_fixed(&inputs, &terrain).unwrap().clone();

    let inst = CockpitInstruments::update_from_sim(
        None,
        &spec,
        &sim.state,
        &tel,
        &inputs,
        15.0,
        29.92,
        Some(PapiIndication::OnGlideTwoWhiteTwoRed),
        ControllerStatus::Connected,
        1.0 / 60.0,
    );
    assert!(inst.rotor_rpm_pct > 90.0);
    assert!(!inst.annotations.is_empty());

    let mut checklist = ChecklistState::for_aircraft(&spec, ChecklistPhase::HelicopterHoverAndAutorot);
    checklist.update_from_sim(&spec, &sim.state, &tel, &inputs);
    assert!(checklist.completion_fraction() > 0.75);

    let mut cam = CockpitCamera::default();
    let rebase = RebaseFrame::default();
    let pose = cam.compute_pose(
        &spec,
        sim.state.pos_ned_m,
        sim.state.attitude,
        &HeadLookState::default(),
        &rebase,
        1.0 / 60.0,
    );
    let _view = pose.view_matrix();
    let _proj = pose.proj_matrix(16.0 / 9.0);

    let kase = wd_scenery::get_airport_by_icao("KASE").unwrap();
    let kase_world = wd_scenery::SceneryWorld::for_airport(kase);
    let taws = wd_cockpit::scan_forward_taws_radar(&kase_world, wd_math::DVec3::new(0.0, 0.0, -3200.0), 156.0, -3.0, 15.0);
    assert_eq!(taws.vsd_profile.len(), 16);
    assert_eq!(taws.sector_bands.len(), 6);
}
