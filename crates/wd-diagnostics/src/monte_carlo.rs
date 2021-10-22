//! Deterministic seeded Monte-Carlo Crosswind & Turbulence Approach Dispersion Campaign.
//! Executes independent short-final fixed-timestep landing trials with perturbed wind shear,
//! crosswind gusts, and lateral offset to quantify statistical touchdown scatter & safety margins.

use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use wd_aircraft::get_aircraft_by_id;
use wd_math::{AtmosphereState, WindField, DEG_TO_RAD, KT_TO_MPS, M_TO_FT};
use wd_scenery::{get_airport_by_icao, SceneryWorld};
use wd_sim::{ControlInputs, CrashReason, FlightSimulator, SimProfile, FIXED_SIM_DT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DispersionCampaignConfig {
    pub aircraft_id: String,
    pub airport_icao: String,
    pub trial_count: usize,
    pub seed: u64,
    pub nominal_crosswind_kt: f64,
    pub gust_spread_kt: f64,
    pub turbulence_intensity: f64,
    pub approach_distance_m: f64,
    pub profile: SimProfile,
}

impl Default for DispersionCampaignConfig {
    fn default() -> Self {
        Self {
            aircraft_id: "wd172_skycrest".into(),
            airport_icao: "KPAE".into(),
            trial_count: 16,
            seed: 49501,
            nominal_crosswind_kt: 11.0,
            gust_spread_kt: 5.5,
            turbulence_intensity: 0.25,
            approach_distance_m: 1200.0,
            profile: SimProfile::Assisted,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DispersionTrialOutcome {
    pub trial_idx: usize,
    pub seed_used: u64,
    pub wind_from_deg: f64,
    pub wind_speed_kt: f64,
    pub gust_kt: f64,
    pub touched_down: bool,
    pub crashed: bool,
    pub crash_reason: CrashReason,
    pub touchdown_along_m: f64,
    pub touchdown_lateral_m: f64,
    pub touchdown_sink_mps: f64,
    pub peak_roll_deg: f64,
    pub final_ground_speed_kt: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DispersionCampaignReport {
    pub config: DispersionCampaignConfig,
    pub runway_length_m: f64,
    pub runway_half_width_m: f64,
    pub successful_touchdowns: usize,
    pub crash_count: usize,
    pub mean_along_touchdown_m: f64,
    pub p95_abs_lateral_error_m: f64,
    pub max_abs_lateral_error_m: f64,
    pub p95_touchdown_sink_mps: f64,
    pub max_touchdown_sink_mps: f64,
    pub inside_runway_width_pct: f64,
    pub trials: Vec<DispersionTrialOutcome>,
    pub campaign_sha256: String,
}

pub fn run_crosswind_dispersion_campaign(
    cfg: &DispersionCampaignConfig,
) -> Result<DispersionCampaignReport, String> {
    if cfg.trial_count == 0 || cfg.trial_count > 128 {
        return Err("trial_count must be between 1 and 128".into());
    }
    let spec = get_aircraft_by_id(&cfg.aircraft_id).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao(&cfg.airport_icao).map_err(|e| e.to_string())?;
    let rwy = ap.primary_runway().clone();
    let world = SceneryWorld::for_airport(ap.clone());

    let rwy_hdg = rwy.end_a.heading_true_deg;
    let rwy_len = rwy.length_m;
    let rwy_half_w = rwy.width_m * 0.5;
    let rwy_dir_n = (rwy_hdg * DEG_TO_RAD).cos();
    let rwy_dir_e = (rwy_hdg * DEG_TO_RAD).sin();
    let td_target_n = rwy.end_a.threshold_north_m + rwy_dir_n * 220.0;
    let td_target_e = rwy.end_a.threshold_east_m + rwy_dir_e * 220.0;

    let mut rng = ChaCha8Rng::seed_from_u64(cfg.seed);
    let mut trials = Vec::with_capacity(cfg.trial_count);

    let approach_ias_mps = if spec.family.is_rotorcraft() {
        22.0
    } else {
        (spec.limits.vs0_kt * 1.28) * KT_TO_MPS
    };

    for idx in 0..cfg.trial_count {
        let trial_seed: u64 = rng.gen();
        let mut trng = ChaCha8Rng::seed_from_u64(trial_seed);

        let side_sign = if idx % 2 == 0 { 1.0 } else { -1.0 };
        let wind_from_deg = (rwy_hdg + side_sign * (65.0 + trng.gen_range(-20.0..20.0))).rem_euclid(360.0);
        let xw_kt = (cfg.nominal_crosswind_kt + trng.gen_range(-2.5..2.5)).max(1.0);
        let gust_kt = trng.gen_range(0.0..cfg.gust_spread_kt.max(0.1));

        let wind = WindField {
            surface_from_deg: wind_from_deg,
            surface_speed_mps: xw_kt * KT_TO_MPS,
            aloft_from_deg: (wind_from_deg + 14.0).rem_euclid(360.0),
            aloft_speed_mps: (xw_kt * 1.35) * KT_TO_MPS,
            gust_speed_mps: gust_kt * KT_TO_MPS,
            turbulence_intensity: cfg.turbulence_intensity.clamp(0.0, 1.0),
            thermals: Vec::new(),
        };

        let mut sim = FlightSimulator::new(
            spec.clone(),
            cfg.profile,
            AtmosphereState::default(),
            wind,
            trial_seed,
        )
        .map_err(|e| e.to_string())?;

        // Initial perturbed final approach position upstream of threshold with small initial lateral bias
        let lat_offset = trng.gen_range(-8.0..8.0);
        let alt_jitter = trng.gen_range(-3.0..3.0);
        let start_n = rwy.end_a.threshold_north_m - rwy_dir_n * cfg.approach_distance_m - rwy_dir_e * lat_offset;
        let start_e = rwy.end_a.threshold_east_m - rwy_dir_e * cfg.approach_distance_m + rwy_dir_n * lat_offset;
        let gs_alt_m = ap.elevation_m + (cfg.approach_distance_m * 0.052) + alt_jitter;

        sim.place_in_flight(
            start_n,
            start_e,
            gs_alt_m,
            rwy_hdg,
            -2.5,
            0.0,
            approach_ias_mps,
            true,
        );

        let mut touched_down = false;
        let mut td_along = 0.0;
        let mut td_lat = 0.0;
        let mut td_sink = 0.0;
        let mut peak_roll = 0.0_f64;

        let max_steps = (45.0 / FIXED_SIM_DT) as usize;
        for step in 0..max_steps {
            let (along_m, _cross_m) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
            let ground_z = world.elevation_at(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
            let agl_m = (-sim.state.pos_ned_m.z - ground_z).max(0.0);

            // Crab/bank lateral alignment + glideslope pitch-power flight director
            let aim_n = if along_m < 280.0 { td_target_n } else { rwy.end_b.threshold_north_m };
            let aim_e = if along_m < 280.0 { td_target_e } else { rwy.end_b.threshold_east_m };
            let bearing = (aim_e - sim.state.pos_ned_m.y)
                .atan2(aim_n - sim.state.pos_ned_m.x)
                .to_degrees()
                .rem_euclid(360.0);
            let gs_vec_n = sim.state.vel_ned_mps.x;
            let gs_vec_e = sim.state.vel_ned_mps.y;
            let ground_track = if gs_vec_n.hypot(gs_vec_e) > 5.0 {
                gs_vec_e.atan2(gs_vec_n).to_degrees().rem_euclid(360.0)
            } else {
                sim.last_telemetry.heading_true_deg
            };
            let track_err = (bearing - ground_track + 540.0).rem_euclid(360.0) - 180.0;
            let target_bank = (track_err * 0.72).clamp(-16.0, 16.0);

            let dist_rem = (280.0 - along_m).max(1.0);
            let desired_alt = ground_z + (dist_rem * 3.0_f64.to_radians().tan()).max(0.0);
            let alt_err_m = desired_alt - (-sim.state.pos_ned_m.z);
            let gs_mps = sim.last_telemetry.ground_speed_kt * KT_TO_MPS;

            let flare = along_m > 10.0 && agl_m < 4.8;
            let desired_vsi_fpm = if flare {
                -220.0
            } else {
                ((-gs_mps * 3.0_f64.to_radians().tan() + alt_err_m * 0.45) * 196.8504).clamp(-920.0, 150.0)
            };
            let v_app = (spec.limits.vs0_kt * 1.18).max(62.0);
            let vsi_err = (desired_vsi_fpm - sim.last_telemetry.vsi_fpm) / 360.0;
            let target_pitch = if flare {
                2.6
            } else {
                (1.6 + vsi_err * 4.5).clamp(-5.0, 7.5)
            };

            let bank_eff = if agl_m < 4.5 { 0.0 } else { target_bank };
            let aileron = (0.048 * (bank_eff - sim.last_telemetry.roll_deg) - 0.58 * sim.state.omega_body_rps.x).clamp(-0.65, 0.65);
            let elevator = (0.088 * (target_pitch - sim.last_telemetry.pitch_deg) - 0.78 * sim.state.omega_body_rps.y).clamp(-0.75, 0.75);
            let rwy_hdg_err = (rwy_hdg - sim.last_telemetry.heading_true_deg + 540.0).rem_euclid(360.0) - 180.0;
            let rudder = if sim.last_telemetry.on_ground || agl_m < 7.0 {
                (0.03 * rwy_hdg_err).clamp(-0.45, 0.45)
            } else {
                (0.02 * track_err).clamp(-0.35, 0.35)
            };
            let throttle = if flare || sim.last_telemetry.on_ground {
                0.0
            } else {
                (0.38 + 0.028 * (v_app - sim.last_telemetry.ias_kt)).clamp(0.06, 0.82)
            };

            let mut inputs = ControlInputs {
                aileron,
                elevator,
                rudder: rudder.clamp(-0.85, 0.85),
                throttle,
                flaps: 0.75,
                gear_down: true,
                brake_left: if touched_down { 0.65 } else { 0.0 },
                brake_right: if touched_down { 0.65 } else { 0.0 },
                ..ControlInputs::default()
            };
            if spec.family.is_rotorcraft() {
                inputs.collective = if agl_m < 5.0 { 0.45 } else { 0.56 };
                inputs.throttle = 0.85;
            }

            let tel = sim.step_fixed(&inputs, &world).map_err(|e| e.to_string())?.clone();
            peak_roll = peak_roll.max(tel.roll_deg.abs());

            if !touched_down && tel.on_ground && step > 10 {
                touched_down = true;
                let (al, cr) = rwy.project_onto_runway(sim.state.pos_ned_m.x, sim.state.pos_ned_m.y);
                td_along = al;
                td_lat = cr;
                td_sink = (-tel.vsi_fpm * (0.3048 / 60.0)).max(0.0);
            }
            if tel.crash != CrashReason::None || (touched_down && tel.ground_speed_kt < 14.0 && step > 60) {
                break;
            }
            if tel.altitude_agl_ft * (1.0 / M_TO_FT) > 260.0 && step > 240 {
                break;
            }
        }

        trials.push(DispersionTrialOutcome {
            trial_idx: idx,
            seed_used: trial_seed,
            wind_from_deg,
            wind_speed_kt: xw_kt,
            gust_kt,
            touched_down,
            crashed: sim.last_telemetry.crash != CrashReason::None,
            crash_reason: sim.last_telemetry.crash,
            touchdown_along_m: td_along,
            touchdown_lateral_m: td_lat,
            touchdown_sink_mps: td_sink,
            peak_roll_deg: peak_roll,
            final_ground_speed_kt: sim.last_telemetry.ground_speed_kt,
        });
    }

    let td_trials: Vec<&DispersionTrialOutcome> = trials.iter().filter(|t| t.touched_down).collect();
    let successful_touchdowns = td_trials.iter().filter(|t| !t.crashed).count();
    let crash_count = trials.iter().filter(|t| t.crashed).count();

    let mean_along = if td_trials.is_empty() {
        0.0
    } else {
        td_trials.iter().map(|t| t.touchdown_along_m).sum::<f64>() / td_trials.len() as f64
    };

    let mut abs_lats: Vec<f64> = td_trials.iter().map(|t| t.touchdown_lateral_m.abs()).collect();
    abs_lats.sort_by(|a, b| a.total_cmp(b));
    let mut sinks: Vec<f64> = td_trials.iter().map(|t| t.touchdown_sink_mps).collect();
    sinks.sort_by(|a, b| a.total_cmp(b));

    let p95_idx = |len: usize| -> usize {
        if len == 0 {
            0
        } else {
            ((len as f64 * 0.95).ceil() as usize).saturating_sub(1).min(len - 1)
        }
    };
    let p95_abs_lateral_error_m = abs_lats.get(p95_idx(abs_lats.len())).copied().unwrap_or(0.0);
    let max_abs_lateral_error_m = abs_lats.last().copied().unwrap_or(0.0);
    let p95_touchdown_sink_mps = sinks.get(p95_idx(sinks.len())).copied().unwrap_or(0.0);
    let max_touchdown_sink_mps = sinks.last().copied().unwrap_or(0.0);
    let inside_cnt = td_trials
        .iter()
        .filter(|t| t.touchdown_lateral_m.abs() <= rwy_half_w && t.touchdown_along_m >= 0.0 && t.touchdown_along_m <= rwy_len)
        .count();
    let inside_runway_width_pct = if td_trials.is_empty() {
        0.0
    } else {
        (inside_cnt as f64 / td_trials.len() as f64) * 100.0
    };

    let digest_in = serde_json::to_vec(&(&cfg.aircraft_id, &cfg.airport_icao, cfg.seed, &trials)).unwrap_or_default();
    let d = Sha256::digest(&digest_in);
    let campaign_sha256: String = d.iter().map(|b| format!("{:02x}", b)).collect();

    Ok(DispersionCampaignReport {
        config: cfg.clone(),
        runway_length_m: rwy_len,
        runway_half_width_m: rwy_half_w,
        successful_touchdowns,
        crash_count,
        mean_along_touchdown_m: mean_along,
        p95_abs_lateral_error_m,
        max_abs_lateral_error_m,
        p95_touchdown_sink_mps,
        max_touchdown_sink_mps,
        inside_runway_width_pct,
        trials,
        campaign_sha256,
    })
}
