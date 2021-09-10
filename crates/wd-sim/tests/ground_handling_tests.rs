use wd_aircraft::get_aircraft_by_id;
use wd_math::DVec3;
use wd_sim::{GroundHandlingState, GroundServiceMode};

#[test]
fn ground_handling_chocks_pushback_hydroplaning_and_aerotow_forces() {
    let sky = get_aircraft_by_id("wd172_skycrest").unwrap();
    let mut gh = GroundHandlingState::default();
    gh.service_mode = GroundServiceMode::ChockedAndTiedDown;
    let f_chock = gh.evaluate_forces(&sky, DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0), DVec3::ZERO, 0.0, 3.0, true, false);
    assert!(f_chock.pushback_force_body_n.x < -1000.0);

    gh.service_mode = GroundServiceMode::PushbackTurnLeft;
    let f_push = gh.evaluate_forces(&sky, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO, 0.0, 0.0, true, false);
    assert!(f_push.pushback_force_body_n.x < -100.0);
    assert!(f_push.pushback_yaw_moment_nm < 0.0);

    gh.service_mode = GroundServiceMode::ChocksRemovedReady;
    gh.runway_contamination_water_mm = 6.0;
    let f_wet = gh.evaluate_forces(&sky, DVec3::ZERO, DVec3::new(35.0, 0.0, 0.0), DVec3::ZERO, 0.0, 35.0, true, false);
    assert!(f_wet.hydroplaning_mu_scale < 0.65);

    gh.aerotow_tug_pos_ned_m = DVec3::new(63.0, 0.0, -50.0);
    gh.aerotow_tug_vel_ned_mps = DVec3::new(32.0, 0.0, 0.0);
    let f_tow = gh.evaluate_forces(&sky, DVec3::new(0.0, 0.0, -50.0), DVec3::new(28.0, 0.0, 0.0), DVec3::ZERO, 0.0, 28.0, false, true);
    assert!(f_tow.aerotow_force_ned_n.x > 500.0);
}
