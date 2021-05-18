//! Closed-loop automated pilot driver for all 24 missions and required demonstrations.

use crate::catalog::{MissionSpec, StartMode};
use crate::runner::{angle_diff_deg, heading_to_ned, MissionOutcome, MissionRunner};
use crate::state::MissionError;
use wd_aircraft::{get_aircraft_by_id, ShippedAircraftId};
use wd_controls::{FlightRecorder, FlightReplay};
use wd_math::{DVec3, M_TO_FT};
use wd_scenery::{get_airport_by_icao, SceneryWorld, TimeOfDayPreset, WeatherCondition, WeatherPreset};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile, FIXED_SIM_DT};

/// Closed-loop flight control pilot driving real 120 Hz `ControlInputs` into `MissionRunner`.
pub struct AutoFlightPilot;

impl AutoFlightPilot {
    pub fn fly_mission(mission: MissionSpec) -> Result<(MissionOutcome, FlightReplay), MissionError> {
        let mut runner = MissionRunner::start(mission.clone())?;
        let mut recorder = FlightRecorder::start(&runner.airport.icao, &runner.sim);
        let max_ticks = (mission.max_duration_s / FIXED_SIM_DT) as u64;

        let mut inputs = ControlInputs::default();
        for _ in 0..max_ticks {
            inputs = Self::compute_mission_inputs(&runner);
            runner.step(&inputs)?;
            recorder.record_tick(&inputs, &runner.sim);
            if runner.is_complete() || runner.sim.state.crash.is_crashed() {
                break;
            }
        }
        if runner.mission.require_landing && runner.landed_cleanly {
            for _ in 0..120 {
                inputs.throttle = 0.0;
                inputs.collective = 0.0;
                inputs.brake_left = 1.0;
                inputs.brake_right = 1.0;
                runner.step(&inputs)?;
                recorder.record_tick(&inputs, &runner.sim);
            }
        }

        let outcome = runner.evaluate_outcome();
        let replay = recorder.finish(&runner.sim);
        Ok((outcome, replay))
    }

    pub fn compute_mission_inputs(runner: &MissionRunner) -> ControlInputs {
        let mut inputs = ControlInputs::default();
        let sim = &runner.sim;
        let tel = &sim.last_telemetry;
        let rwy = runner.airport.primary_runway();

        if sim.spec.family.is_rotorcraft() {
            return Self::compute_rotor_inputs(runner);
        }

        let active_gate = runner
            .mission
            .gates
            .get(runner.next_gate_idx)
            .map(|g| runner.mission.gate_world_ned(g, &runner.world));

        // Parking stand start: taxi onto runway centerline once, then latch takeoff mode
        if matches!(runner.mission.start_mode, StartMode::ParkingStand { .. })
            && tel.on_ground
            && !runner.was_airborne
            && sim.state.vel_ned_mps.length() < 12.0
        {
            let (along, cross) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
            let hdg_to_rwy_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
            if cross.abs() > 16.0 || hdg_to_rwy_err.abs() > 16.0 {
                let aim_along = (along + 320.0).clamp(400.0, rwy.length_m - 600.0);
                let target_n = rwy.end_a.threshold_north_m + rwy.end_a.heading_true_deg.to_radians().cos() * aim_along;
                let target_e = rwy.end_a.threshold_east_m + rwy.end_a.heading_true_deg.to_radians().sin() * aim_along;
                let tgt_hdg = if cross.abs() > 10.0 {
                    heading_to_ned(sim.state.pos_ned_m, DVec3::new(target_n, target_e, -rwy.elevation_m))
                } else {
                    rwy.end_a.heading_true_deg
                };
                let hdg_err = angle_diff_deg(tgt_hdg, tel.heading_true_deg);
                inputs.throttle = if tel.ground_speed_kt < 16.0 { 0.46 } else { 0.18 };
                inputs.rudder = (hdg_err / 14.0).clamp(-0.90, 0.90);
                inputs.flaps = 0.25;
                return inputs;
            }
        }

        // Glider unpowered glide & runway-aligned landing
        if sim.spec.propulsion.kind == wd_aircraft::EngineKind::UnpoweredGlider {
            inputs.engine_running_cmd = false;
            inputs.throttle = 0.0;
            inputs.mixture = 0.0;
            inputs.gear_down = true;
            if tel.on_ground && runner.was_airborne {
                inputs.brake_left = 0.9;
                inputs.brake_right = 0.9;
                inputs.spoilers = 1.0;
                let hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
                inputs.rudder = (hdg_err / 18.0).clamp(-0.5, 0.5);
                return inputs;
            }
            let (along, cross) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
            let ground_track = sim.state.vel_ned_mps.y.atan2(sim.state.vel_ned_mps.x).to_degrees().rem_euclid(360.0);
            let desired_track = (rwy.end_a.heading_true_deg - (cross * 0.22).clamp(-22.0, 22.0)).rem_euclid(360.0);
            let track_err = angle_diff_deg(desired_track, ground_track);
            let target_roll = (track_err * 0.90).clamp(-20.0, 20.0);

            let height_above_rwy_m = (-sim.state.pos_ned_m.z - rwy.elevation_m).max(0.0);
            let aim_along = 360.0;
            let gs_alt_m = (aim_along - along).max(0.0) * 3.1_f64.to_radians().tan();
            let alt_err_m = gs_alt_m - height_above_rwy_m;
            let gs_mps = sim.state.vel_ned_mps.x.hypot(sim.state.vel_ned_mps.y).max(18.0);
            let flare = along > 10.0 && height_above_rwy_m < 9.0;
            let desired_vsi_fpm = if flare {
                -90.0
            } else {
                (-gs_mps * 3.1_f64.to_radians().tan() + alt_err_m * 0.35) * 196.8504
            }
            .clamp(-850.0, 200.0);
            let vsi_err = (desired_vsi_fpm - tel.vsi_fpm) / 380.0;
            let target_pitch = if flare { 4.8 } else { (1.5 + vsi_err * 3.2).clamp(-4.5, 6.5) };
            inputs.spoilers = if alt_err_m < -6.0 || (along > 50.0 && height_above_rwy_m < 30.0) {
                0.75
            } else {
                0.0
            };
            inputs.aileron = (0.048 * (target_roll - tel.roll_deg) - 0.58 * sim.state.omega_body_rps.x).clamp(-0.6, 0.6);
            inputs.elevator = (0.088 * (target_pitch - tel.pitch_deg) - 0.78 * sim.state.omega_body_rps.y).clamp(-0.65, 0.65);
            inputs.rudder = (0.025 * angle_diff_deg(desired_track, tel.heading_true_deg)).clamp(-0.4, 0.4);
            return inputs;
        }

        // Powered fixed-wing: Approach & Crosswind-compensated 3-deg PAPI Glideslope Landing
        let gates_done = runner.next_gate_idx >= runner.mission.gates.len();
        if runner.mission.require_landing && gates_done {
            if tel.on_ground && runner.was_airborne {
                inputs.throttle = if sim.spec.propulsion.has_reverse_thrust && tel.ground_speed_kt > 30.0 {
                    -0.25
                } else {
                    0.0
                };
                inputs.spoilers = 1.0;
                inputs.brake_left = 0.85;
                inputs.brake_right = 0.85;
                let hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
                inputs.rudder = (hdg_err / 18.0).clamp(-0.55, 0.55);
                return inputs;
            }
            let (along, cross) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
            let ground_track = sim.state.vel_ned_mps.y.atan2(sim.state.vel_ned_mps.x).to_degrees().rem_euclid(360.0);
            let intercept_angle = (cross * 0.55).clamp(-28.0, 28.0);
            let desired_track = (rwy.end_a.heading_true_deg - intercept_angle).rem_euclid(360.0);
            let track_err = angle_diff_deg(desired_track, ground_track);
            let target_roll = (track_err * 0.95).clamp(-20.0, 20.0);

            let height_above_rwy_m = (-sim.state.pos_ned_m.z - rwy.elevation_m).max(0.0);
            let aim_along = (rwy.length_m * 0.08).clamp(40.0, 190.0);
            let gs_alt_m = (aim_along - along).max(0.0) * 3.0_f64.to_radians().tan();
            let alt_err_m = gs_alt_m - height_above_rwy_m;
            let gs_mps = sim.state.vel_ned_mps.x.hypot(sim.state.vel_ned_mps.y).max(20.0);

            let is_jet = sim.spec.family == wd_aircraft::AircraftFamily::RegionalJet;
            let short_strip = rwy.length_m < 1000.0;
            let flare_h = if is_jet { 8.5 } else if short_strip { 3.0 } else { 4.8 };
            let flare = along > 10.0 && height_above_rwy_m < flare_h;
            let desired_vsi_fpm = if flare {
                if is_jet { -180.0 } else if short_strip { -320.0 } else { -220.0 }
            } else {
                ((-gs_mps * 3.0_f64.to_radians().tan() + alt_err_m * 0.45) * 196.8504).clamp(-980.0, 150.0)
            };

            let v_app = (sim.spec.limits.vs0_kt * if short_strip { 1.12 } else { 1.16 }).max(62.0);
            let vsi_err = (desired_vsi_fpm - tel.vsi_fpm) / 360.0;
            let target_pitch = if flare {
                if is_jet { 4.2 } else if short_strip { 1.4 } else { 2.6 }
            } else {
                (1.6 + vsi_err * 4.5).clamp(-5.0, 7.5)
            };

            inputs.gear_down = true;
            inputs.flaps = 0.90;
            inputs.spoilers = if !flare && (alt_err_m < -4.0 || tel.ias_kt > v_app + 4.0) { 0.75 } else { 0.0 };
            inputs.throttle = if flare {
                0.0
            } else {
                (0.38 + 0.028 * (v_app - tel.ias_kt)).clamp(0.06, 0.82)
            };
            inputs.aileron = (0.048 * (target_roll - tel.roll_deg) - 0.58 * sim.state.omega_body_rps.x).clamp(-0.65, 0.65);
            inputs.elevator = (0.088 * (target_pitch - tel.pitch_deg) - 0.78 * sim.state.omega_body_rps.y).clamp(-0.75, 0.75);
            let rwy_hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
            inputs.rudder = if height_above_rwy_m < 7.0 {
                (0.03 * rwy_hdg_err).clamp(-0.45, 0.45)
            } else {
                (0.02 * track_err).clamp(-0.35, 0.35)
            };
            return inputs;
        }

        // Takeoff & Climb through departure gates
        inputs.throttle = 1.0;
        inputs.flaps = if tel.altitude_agl_ft < 250.0 { 0.25 } else { 0.0 };
        inputs.gear_down = tel.altitude_agl_ft < 80.0;

        if tel.on_ground {
            let hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
            inputs.rudder = (hdg_err / 18.0).clamp(-0.6, 0.6);
            if tel.ias_kt >= sim.spec.limits.vr_kt * 0.92 {
                let target_pitch = 9.0;
                inputs.elevator = (0.11 * (target_pitch - tel.pitch_deg) - 0.6 * sim.state.omega_body_rps.y).clamp(-0.85, 0.85);
            }
        } else {
            let target_ned = active_gate.unwrap_or_else(|| {
                DVec3::new(
                    sim.state.pos_ned_m.x + rwy.end_a.heading_true_deg.to_radians().cos() * 1500.0,
                    sim.state.pos_ned_m.y + rwy.end_a.heading_true_deg.to_radians().sin() * 1500.0,
                    sim.state.pos_ned_m.z - 250.0,
                )
            });
            let tgt_hdg = heading_to_ned(sim.state.pos_ned_m, target_ned);
            let ground_track = sim.state.vel_ned_mps.y.atan2(sim.state.vel_ned_mps.x).to_degrees().rem_euclid(360.0);
            let track_err = angle_diff_deg(tgt_hdg, ground_track);
            let target_roll = (track_err * 0.7).clamp(-22.0, 22.0);
            let gate_alt_ft = (-target_ned.z) * M_TO_FT;
            let alt_err_ft = gate_alt_ft - tel.altitude_msl_ft;
            let target_pitch = (6.5 + alt_err_ft * 0.016).clamp(2.5, 11.5);
            inputs.aileron = (0.045 * (target_roll - tel.roll_deg) - 0.55 * sim.state.omega_body_rps.x).clamp(-0.65, 0.65);
            inputs.elevator = (0.075 * (target_pitch - tel.pitch_deg) - 0.65 * sim.state.omega_body_rps.y).clamp(-0.7, 0.7);
            inputs.rudder = (0.02 * track_err).clamp(-0.35, 0.35);
        }
        inputs
    }

    fn compute_rotor_inputs(runner: &MissionRunner) -> ControlInputs {
        let mut inputs = ControlInputs::default();
        let sim = &runner.sim;
        let tel = &sim.last_telemetry;
        let pad = runner.airport.helipads.first().expect("airport must have helipad");
        let rwy = runner.airport.primary_runway();

        // Autorotation lesson: maintain 55-62 kt glide until 85 ft AGL to stay clear of VRS,
        // then flare smoothly and cushion collective onto the field.
        if matches!(runner.mission.start_mode, StartMode::AirborneAutorotation { .. }) {
            inputs.engine_running_cmd = false;
            inputs.throttle = 0.0;
            inputs.mixture = 0.0;
            inputs.rotor_governor = false;
            if tel.on_ground && runner.was_airborne {
                inputs.collective = 0.02;
                return inputs;
            }
            let agl_ft = tel.altitude_agl_ft;
            let target_pitch = if agl_ft < 20.0 {
                2.0
            } else if agl_ft < 75.0 {
                7.5
            } else {
                -2.0
            };
            inputs.collective = if agl_ft < 34.0 {
                0.84
            } else if agl_ft < 72.0 {
                0.48
            } else {
                0.28
            };
            inputs.elevator = (0.068 * (target_pitch - tel.pitch_deg) - 0.85 * sim.state.omega_body_rps.y).clamp(-0.68, 0.68);
            inputs.aileron = (-0.065 * tel.roll_deg - 0.85 * sim.state.omega_body_rps.x).clamp(-0.55, 0.55);
            inputs.rudder = (-0.9 * sim.state.omega_body_rps.z).clamp(-0.5, 0.5);
            return inputs;
        }

        // Powered helicopter hover / approach / landing with density-altitude compensation
        inputs.throttle = 1.0;
        inputs.rotor_governor = true;

        let gates_done = runner.next_gate_idx >= runner.mission.gates.len();
        let hover_done = runner.hover_hold_s >= runner.mission.require_hover_hold_s;

        if gates_done && hover_done && tel.on_ground && runner.was_airborne {
            inputs.collective = 0.02;
            return inputs;
        }

        let target_ned = if let Some(g) = runner.mission.gates.get(runner.next_gate_idx) {
            runner.mission.gate_world_ned(g, &runner.world)
        } else {
            DVec3::new(pad.north_m, pad.east_m, -(pad.elevation_m + 15.0))
        };

        let dist_horiz = (target_ned.x - sim.state.pos_ned_m.x).hypot(target_ned.y - sim.state.pos_ned_m.y);
        let agl_m = tel.altitude_agl_ft / M_TO_FT;
        let atm = sim.atmosphere.sample(sim.state.altitude_msl_m());
        let sigma_boost = (1.0 / atm.sigma.sqrt()).clamp(1.0, 1.12);

        if gates_done && hover_done {
            let target_vsi_mps = if agl_m > 3.0 { -2.2 } else { -1.1 };
            let vsi_mps = -sim.state.vel_ned_mps.z;
            let base_col = if agl_m < 3.0 { 0.22 } else { 0.31 };
            inputs.collective = (base_col + (target_vsi_mps - vsi_mps) * 0.12).clamp(0.05, 0.65);
        } else {
            let target_agl_m = (-target_ned.z - runner.world.elevation_at(target_ned.x, target_ned.y)).clamp(12.0, 28.0);
            let alt_err_m = target_agl_m - agl_m;
            let target_vsi_mps = (alt_err_m * 0.55).clamp(-2.8, 3.0);
            let vsi_mps = -sim.state.vel_ned_mps.z;
            let hover_col = (if sim.spec.id == "wd412_alpine" { 0.59 } else { 0.56 }) * sigma_boost;
            inputs.collective = (hover_col + (target_vsi_mps - vsi_mps) * 0.10).clamp(0.10, 0.96);
        }

        let desired_vel_ned = if dist_horiz > 25.0 {
            let dir_n = (target_ned.x - sim.state.pos_ned_m.x) / dist_horiz;
            let dir_e = (target_ned.y - sim.state.pos_ned_m.y) / dist_horiz;
            let spd = (dist_horiz * 0.12).clamp(2.0, 20.0);
            DVec3::new(dir_n * spd, dir_e * spd, 0.0)
        } else {
            DVec3::new(
                (target_ned.x - sim.state.pos_ned_m.x) * 0.25,
                (target_ned.y - sim.state.pos_ned_m.y) * 0.25,
                0.0,
            )
        };
        let vel_err_ned = desired_vel_ned - DVec3::new(sim.state.vel_ned_mps.x, sim.state.vel_ned_mps.y, 0.0);
        let vel_err_body = sim.state.attitude.rotate_world_to_body(vel_err_ned);

        let target_pitch_deg = (-vel_err_body.x * 1.15).clamp(-10.0, 10.0);
        let target_roll_deg = (vel_err_body.y * 1.15).clamp(-10.0, 10.0);
        inputs.elevator = (0.068 * (target_pitch_deg - tel.pitch_deg) - 0.85 * sim.state.omega_body_rps.y).clamp(-0.65, 0.65);
        inputs.aileron = (0.068 * (target_roll_deg - tel.roll_deg) - 0.85 * sim.state.omega_body_rps.x).clamp(-0.65, 0.65);

        let tgt_hdg = if dist_horiz > 60.0 {
            heading_to_ned(sim.state.pos_ned_m, target_ned)
        } else {
            rwy.end_a.heading_true_deg
        };
        let hdg_err = angle_diff_deg(tgt_hdg, tel.heading_true_deg);
        inputs.rudder = (0.025 * hdg_err - 0.8 * sim.state.omega_body_rps.z).clamp(-0.6, 0.6);
        inputs
    }
}

/// Required Demonstration 1:
/// Start on a light airplane parking stand (`KPAE` `GA-Stand-1`), taxi to runway, fly crosswind circuit,
/// and land back at `KPAE` RWY 16R.
pub fn run_demonstration_fixed_wing_crosswind() -> Result<(MissionOutcome, FlightReplay), MissionError> {
    let airport = get_airport_by_icao("KPAE").unwrap();
    let world = SceneryWorld::for_airport(airport.clone());
    let rwy = airport.primary_runway();
    let spec = get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).unwrap();
    let weather = WeatherCondition::from_presets(
        WeatherPreset::CrosswindGusts,
        TimeOfDayPreset::GoldenHour,
        rwy.end_a.heading_true_deg,
    );
    let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, weather.atmosphere, weather.wind, 2026)
        .map_err(|e| MissionError::InvalidMission("demo_fw".into(), e.to_string()))?;

    let stand = &airport.parking_stands[0];
    sim.place_on_ground(stand.north_m, stand.east_m, stand.heading_true_deg, &world, true);

    let mut recorder = FlightRecorder::start("KPAE", &sim);
    let mut route = Vec::new();
    let mut max_sink = 0.0_f64;
    let mut landed_on_rwy = false;
    let mut was_airborne = false;

    let hdg_rad = rwy.end_a.heading_true_deg.to_radians();
    let dn = hdg_rad.cos();
    let de = hdg_rad.sin();
    let right_n = -de;
    let right_e = dn;

    // Crosswind circuit waypoints: climb -> crosswind -> downwind -> base -> final
    let wps = [
        DVec3::new(rwy.end_b.threshold_north_m + dn * 550.0, rwy.end_b.threshold_east_m + de * 550.0, -(rwy.elevation_m + 145.0)),
        DVec3::new(rwy.end_b.threshold_north_m + dn * 850.0 + right_n * 850.0, rwy.end_b.threshold_east_m + de * 850.0 + right_e * 850.0, -(rwy.elevation_m + 225.0)),
        DVec3::new(rwy.end_a.threshold_north_m - dn * 1450.0 + right_n * 850.0, rwy.end_a.threshold_east_m - de * 1450.0 + right_e * 850.0, -(rwy.elevation_m + 210.0)),
        DVec3::new(rwy.end_a.threshold_north_m - dn * 1450.0, rwy.end_a.threshold_east_m - de * 1450.0, -(rwy.elevation_m + 105.0)),
    ];
    let mut wp_idx = 0usize;
    let mut taxi_done = false;

    for tick in 0..48_000u64 {
        let tel = sim.last_telemetry.clone();
        if !tel.on_ground {
            was_airborne = true;
        }
        if tick % 30 == 0 {
            let p = sim.state.pos_ned_m;
            route.push([p.x, p.y, p.z]);
        }

        let mut inputs = ControlInputs::default();
        if !taxi_done {
            let (along, cross) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
            let aim_along = (along + 320.0).clamp(400.0, rwy.length_m - 600.0);
            let taxi_pt = DVec3::new(
                rwy.end_a.threshold_north_m + dn * aim_along,
                rwy.end_a.threshold_east_m + de * aim_along,
                -rwy.elevation_m,
            );
            let tgt_hdg = if cross.abs() > 10.0 {
                heading_to_ned(sim.state.pos_ned_m, taxi_pt)
            } else {
                rwy.end_a.heading_true_deg
            };
            let hdg_err = angle_diff_deg(tgt_hdg, tel.heading_true_deg);
            inputs.throttle = if tel.ground_speed_kt < 16.0 { 0.46 } else { 0.18 };
            inputs.rudder = (hdg_err / 14.0).clamp(-0.90, 0.90);
            inputs.flaps = 0.25;
            if cross.abs() <= 14.0 && angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg).abs() < 14.0 {
                taxi_done = true;
            }
        } else if !was_airborne || (wp_idx == 0 && tel.altitude_agl_ft < 180.0) {
            inputs.throttle = 1.0;
            inputs.flaps = 0.25;
            if tel.on_ground {
                let hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
                inputs.rudder = (hdg_err / 18.0).clamp(-0.6, 0.6);
                if tel.ias_kt > 52.0 {
                    inputs.elevator = (0.11 * (8.5 - tel.pitch_deg) - 0.6 * sim.state.omega_body_rps.y).clamp(-0.85, 0.85);
                }
            } else {
                let hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
                inputs.aileron = (0.045 * ((hdg_err * 0.6).clamp(-18.0, 18.0) - tel.roll_deg) - 0.55 * sim.state.omega_body_rps.x).clamp(-0.6, 0.6);
                inputs.elevator = (0.075 * (7.5 - tel.pitch_deg) - 0.65 * sim.state.omega_body_rps.y).clamp(-0.7, 0.7);
            }
        } else if wp_idx < wps.len() {
            let tgt = wps[wp_idx];
            let dist = (tgt.x - sim.state.pos_ned_m.x).hypot(tgt.y - sim.state.pos_ned_m.y);
            if dist < 340.0 {
                wp_idx += 1;
            }
            let tgt_hdg = heading_to_ned(sim.state.pos_ned_m, tgt);
            let ground_track = sim.state.vel_ned_mps.y.atan2(sim.state.vel_ned_mps.x).to_degrees().rem_euclid(360.0);
            let track_err = angle_diff_deg(tgt_hdg, ground_track);
            let target_roll = (track_err * 0.75).clamp(-25.0, 25.0);
            let tgt_alt_ft = (-tgt.z) * M_TO_FT;
            let alt_err = tgt_alt_ft - tel.altitude_msl_ft;
            let target_pitch = (2.2 + alt_err * 0.025).clamp(-4.0, 9.0);
            inputs.throttle = if wp_idx >= 3 { 0.45 } else { 0.82 };
            inputs.flaps = if wp_idx >= 3 { 0.5 } else { 0.0 };
            inputs.aileron = (0.045 * (target_roll - tel.roll_deg) - 0.55 * sim.state.omega_body_rps.x).clamp(-0.65, 0.65);
            inputs.elevator = (0.075 * (target_pitch - tel.pitch_deg) - 0.65 * sim.state.omega_body_rps.y).clamp(-0.7, 0.7);
            inputs.rudder = (0.02 * track_err).clamp(-0.4, 0.4);
        } else {
            if tel.on_ground && was_airborne {
                inputs.throttle = 0.0;
                inputs.brake_left = 0.85;
                inputs.brake_right = 0.85;
                let hdg_err = angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg);
                inputs.rudder = (hdg_err / 18.0).clamp(-0.5, 0.5);
                if tel.ground_speed_kt < 12.0 && rwy.contains_point(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y, 15.0) {
                    landed_on_rwy = true;
                }
            } else {
                let (along, cross) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
                let ground_track = sim.state.vel_ned_mps.y.atan2(sim.state.vel_ned_mps.x).to_degrees().rem_euclid(360.0);
                let desired_track = (rwy.end_a.heading_true_deg - (cross * 0.55).clamp(-26.0, 26.0)).rem_euclid(360.0);
                let track_err = angle_diff_deg(desired_track, ground_track);
                let target_roll = (track_err * 0.95).clamp(-20.0, 20.0);
                let height_above_rwy_m = (-sim.state.pos_ned_m.z - rwy.elevation_m).max(0.0);
                let gs_alt_m = (210.0 - along).max(0.0) * 3.0_f64.to_radians().tan();
                let alt_err_m = gs_alt_m - height_above_rwy_m;
                let gs_mps = sim.state.vel_ned_mps.x.hypot(sim.state.vel_ned_mps.y).max(18.0);
                let flare = along > 10.0 && height_above_rwy_m < 8.5;
                let desired_vsi_fpm = if flare {
                    -140.0
                } else {
                    ((-gs_mps * 3.0_f64.to_radians().tan() + alt_err_m * 0.42) * 196.8504).clamp(-950.0, 180.0)
                };
                let vsi_err = (desired_vsi_fpm - tel.vsi_fpm) / 380.0;
                let target_pitch = if flare { 3.2 } else { (1.8 + vsi_err * 4.5).clamp(-5.0, 8.0) };
                inputs.flaps = 0.85;
                inputs.throttle = if flare { 0.04 } else { (0.42 + 0.028 * (64.0 - tel.ias_kt)).clamp(0.10, 0.84) };
                inputs.aileron = (0.048 * (target_roll - tel.roll_deg) - 0.58 * sim.state.omega_body_rps.x).clamp(-0.65, 0.65);
                inputs.elevator = (0.088 * (target_pitch - tel.pitch_deg) - 0.78 * sim.state.omega_body_rps.y).clamp(-0.75, 0.75);
                inputs.rudder = (0.025 * angle_diff_deg(rwy.end_a.heading_true_deg, tel.heading_true_deg)).clamp(-0.4, 0.4);
            }
        }

        let prev_ground = sim.state.on_ground;
        let next_tel = sim
            .step_fixed(&inputs, &world)
            .map_err(|e| MissionError::InvalidMission("demo_fw".into(), e.to_string()))?
            .clone();
        recorder.record_tick(&inputs, &sim);
        if !prev_ground && next_tel.on_ground {
            let sink = (-next_tel.vsi_fpm / 196.8504).max(0.0);
            if sink > max_sink {
                max_sink = sink;
            }
        }
        if landed_on_rwy || sim.state.crash.is_crashed() {
            break;
        }
    }

    let passed = !sim.state.crash.is_crashed() && was_airborne && landed_on_rwy;
    let outcome = MissionOutcome {
        mission_id: "DEMO_01_parking_stand_crosswind_circuit_landing".into(),
        aircraft_id: sim.spec.id.clone(),
        airport_icao: "KPAE".into(),
        passed,
        score: if passed { 96 } else { 30 },
        gates_cleared: wp_idx,
        total_gates: wps.len(),
        airborne_duration_s: sim.state.airborne_time_s,
        hover_hold_s: 0.0,
        max_touchdown_sink_mps: max_sink,
        min_rotor_rpm_pct: 0.0,
        crash_reason: sim.state.crash,
        failure_reason: if passed { None } else { Some("did not complete full parking-stand circuit landing".into()) },
        route_samples_ned: route,
    };
    let replay = recorder.finish(&sim);
    Ok((outcome, replay))
}

/// Required Demonstration 2:
/// Separate helicopter approach & hover trial (`L07_rotor2_confined_mountain_pad`).
pub fn run_demonstration_helicopter_hover() -> Result<(MissionOutcome, FlightReplay), MissionError> {
    let mission = crate::catalog::get_mission_by_id("L07_rotor2_confined_mountain_pad")?;
    AutoFlightPilot::fly_mission(mission)
}
