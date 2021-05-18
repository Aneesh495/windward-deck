//! Mission runner, start/finish gate checks, hover stability checks, and atomic checkpoint/restore.

use crate::catalog::{MissionSpec, StartMode};
use crate::state::MissionError;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::path::Path;
use wd_aircraft::get_aircraft_by_id;
use wd_math::{wrap_pi, DVec3, KT_TO_MPS};
use wd_scenery::{get_airport_by_icao, AirportSpec, SceneryWorld, WeatherCondition};
use wd_sim::{ControlInputs, CrashReason, FlightSimulator, SimSnapshot, TerrainSurfaceQuery, FIXED_SIM_DT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionOutcome {
    pub mission_id: String,
    pub aircraft_id: String,
    pub airport_icao: String,
    pub passed: bool,
    pub score: u32,
    pub gates_cleared: usize,
    pub total_gates: usize,
    pub airborne_duration_s: f64,
    pub hover_hold_s: f64,
    pub max_touchdown_sink_mps: f64,
    pub min_rotor_rpm_pct: f64,
    pub crash_reason: CrashReason,
    pub failure_reason: Option<String>,
    pub route_samples_ned: Vec<[f64; 3]>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionCheckpoint {
    pub schema_version: u32,
    pub mission_id: String,
    pub snapshot: SimSnapshot,
    pub next_gate_idx: usize,
    pub hover_hold_s: f64,
    pub was_airborne: bool,
    pub landed_cleanly: bool,
    pub max_touchdown_sink_mps: f64,
    pub min_rotor_rpm_pct: f64,
    pub elapsed_s: f64,
    pub checkpoint_sha256: String,
}

impl MissionCheckpoint {
    pub fn compute_sha256(&self) -> String {
        // Quantize floating-point values to 1e-9 precision strings via canonical JSON so
        // cross-platform decimal serialization roundtrips never perturb the integrity digest.
        let mut copy = self.clone();
        copy.checkpoint_sha256.clear();
        let val = serde_json::to_value(&copy).unwrap_or_default();
        let canonical = canonicalize_json(&val);
        let bytes = serde_json::to_vec(&canonical).unwrap_or_default();
        let d = Sha256::digest(&bytes);
        d.iter().map(|b| format!("{:02x}", b)).collect()
    }

    pub fn save_atomic(&self, path: &Path) -> Result<(), MissionError> {
        let json = serde_json::to_string_pretty(self).map_err(|e| MissionError::Io(e.to_string()))?;
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| MissionError::Io(e.to_string()))?;
        }
        let tmp = path.with_extension("ckpt.tmp");
        std::fs::write(&tmp, json).map_err(|e| MissionError::Io(e.to_string()))?;
        std::fs::rename(&tmp, path).map_err(|e| MissionError::Io(e.to_string()))?;
        Ok(())
    }

    pub fn load_verified(path: &Path) -> Result<Self, MissionError> {
        let text = std::fs::read_to_string(path).map_err(|e| MissionError::Io(e.to_string()))?;
        let ckpt: Self = serde_json::from_str(&text).map_err(|e| MissionError::Io(e.to_string()))?;
        if ckpt.compute_sha256() != ckpt.checkpoint_sha256 {
            return Err(MissionError::CheckpointIntegrity(
                "checkpoint_sha256 verification failed".into(),
            ));
        }
        Ok(ckpt)
    }
}

pub struct MissionRunner {
    pub mission: MissionSpec,
    pub airport: AirportSpec,
    pub world: SceneryWorld,
    pub sim: FlightSimulator,
    pub next_gate_idx: usize,
    pub hover_hold_s: f64,
    pub was_airborne: bool,
    pub prev_on_ground: bool,
    pub landed_cleanly: bool,
    pub max_touchdown_sink_mps: f64,
    pub min_rotor_rpm_pct: f64,
    pub elapsed_s: f64,
    pub route_samples_ned: Vec<[f64; 3]>,
}

impl MissionRunner {
    pub fn start(mission: MissionSpec) -> Result<Self, MissionError> {
        mission.validate()?;
        let airport = get_airport_by_icao(&mission.airport_icao)
            .map_err(|e| MissionError::InvalidMission(mission.id.clone(), e.to_string()))?;
        let world = SceneryWorld::for_airport(airport.clone());
        let rwy = airport.primary_runway();
        let mut weather = WeatherCondition::from_presets(
            mission.weather,
            mission.time_of_day,
            rwy.end_a.heading_true_deg,
        );
        // Add thermals near Sedona Mesa for glider lessons/missions
        if mission.aircraft_id == wd_aircraft::ShippedAircraftId::Wd24Albatross {
            weather.wind.thermals.push(wd_math::ThermalCell {
                center_north_m: rwy.end_a.threshold_north_m - 1100.0,
                center_east_m: rwy.end_a.threshold_east_m - 800.0,
                radius_m: 650.0,
                base_alt_m: airport.elevation_m + 30.0,
                top_alt_m: airport.elevation_m + 1800.0,
                peak_updraft_mps: 3.2,
            });
        }

        let spec = get_aircraft_by_id(mission.aircraft_id.as_str())
            .map_err(|e| MissionError::InvalidMission(mission.id.clone(), e.to_string()))?;
        let mut sim = FlightSimulator::new(spec, mission.profile, weather.atmosphere, weather.wind, 101)
            .map_err(|e| MissionError::InvalidMission(mission.id.clone(), e.to_string()))?;

        match mission.start_mode {
            StartMode::ParkingStand { stand_index } => {
                let stand = airport
                    .parking_stands
                    .get(stand_index)
                    .unwrap_or(&airport.parking_stands[0]);
                sim.place_on_ground(stand.north_m, stand.east_m, stand.heading_true_deg, &world, true);
            }
            StartMode::RunwayThreshold => {
                let hdg = rwy.end_a.heading_true_deg;
                let n = rwy.end_a.threshold_north_m + hdg.to_radians().cos() * 45.0;
                let e = rwy.end_a.threshold_east_m + hdg.to_radians().sin() * 45.0;
                sim.place_on_ground(n, e, hdg, &world, true);
            }
            StartMode::Helipad => {
                let pad = airport.helipads.first().expect("airport must have helipad");
                sim.place_on_ground(pad.north_m, pad.east_m, rwy.end_a.heading_true_deg, &world, true);
            }
            StartMode::AirborneApproach {
                distance_before_threshold_m,
                alt_agl_m,
                tas_kt,
                crosswind_offset_m,
            } => {
                let hdg = rwy.end_a.heading_true_deg;
                let hdg_rad = hdg.to_radians();
                let n = rwy.end_a.threshold_north_m - hdg_rad.cos() * distance_before_threshold_m
                    + (-hdg_rad.sin()) * crosswind_offset_m;
                let e = rwy.end_a.threshold_east_m - hdg_rad.sin() * distance_before_threshold_m
                    + hdg_rad.cos() * crosswind_offset_m;
                let ref_elev = airport.elevation_m.max(world.elevation_at(n, e));
                sim.place_in_flight(n, e, ref_elev + alt_agl_m, hdg, 0.5, 0.0, tas_kt * KT_TO_MPS, true);
            }
            StartMode::AirborneAutorotation { alt_agl_m, tas_kt } => {
                let hdg = rwy.end_a.heading_true_deg;
                let hdg_rad = hdg.to_radians();
                let n = rwy.end_a.threshold_north_m - hdg_rad.cos() * 680.0;
                let e = rwy.end_a.threshold_east_m - hdg_rad.sin() * 680.0;
                let ref_elev = airport.elevation_m.max(world.elevation_at(n, e));
                sim.place_in_flight(n, e, ref_elev + alt_agl_m, hdg, -3.5, 0.0, tas_kt * KT_TO_MPS, true);
                sim.state.engine_spool = 0.0;
            }
        }

        let prev_on_ground = sim.state.on_ground;
        let min_rpm = if sim.spec.family.is_rotorcraft() { 100.0 } else { 0.0 };
        Ok(Self {
            mission,
            airport,
            world,
            sim,
            next_gate_idx: 0,
            hover_hold_s: 0.0,
            was_airborne: !prev_on_ground,
            prev_on_ground,
            landed_cleanly: false,
            max_touchdown_sink_mps: 0.0,
            min_rotor_rpm_pct: min_rpm,
            elapsed_s: 0.0,
            route_samples_ned: Vec::new(),
        })
    }

    pub fn step(&mut self, inputs: &ControlInputs) -> Result<(), MissionError> {
        let tel = self
            .sim
            .step_fixed(inputs, &self.world)
            .map_err(|e| MissionError::InvalidMission(self.mission.id.clone(), e.to_string()))?
            .clone();

        self.elapsed_s += FIXED_SIM_DT;
        if self.sim.state.tick_count % 30 == 0 {
            let p = self.sim.state.pos_ned_m;
            self.route_samples_ned.push([p.x, p.y, p.z]);
        }

        if !tel.on_ground {
            self.was_airborne = true;
        }
        if self.sim.spec.family.is_rotorcraft() && tel.rotor_rpm_pct < self.min_rotor_rpm_pct {
            self.min_rotor_rpm_pct = tel.rotor_rpm_pct;
        }

        // Check gate sequence
        if let Some(gate) = self.mission.gates.get(self.next_gate_idx) {
            let target_ned = self.mission.gate_world_ned(gate, &self.world);
            let dist_horiz = (self.sim.state.pos_ned_m.x - target_ned.x)
                .hypot(self.sim.state.pos_ned_m.y - target_ned.y);
            let dist_vert = (self.sim.state.pos_ned_m.z - target_ned.z).abs();
            if dist_horiz <= gate.radius_m && dist_vert <= gate.radius_m * 0.75 {
                self.next_gate_idx += 1;
            }
        }

        // Hover stability box check for helicopter lessons/SAR missions
        if self.mission.require_hover_hold_s > 0.0 && !tel.on_ground {
            if tel.altitude_agl_ft >= 12.0 && tel.altitude_agl_ft <= 120.0 && tel.ground_speed_kt < 14.0 {
                self.hover_hold_s += FIXED_SIM_DT;
            }
        }

        // Touchdown detection
        if !self.prev_on_ground && tel.on_ground {
            let sink_mps = (-tel.vsi_fpm / 196.8504).max(0.0);
            if sink_mps > self.max_touchdown_sink_mps {
                self.max_touchdown_sink_mps = sink_mps;
            }
            if !tel.crash.is_crashed() && sink_mps <= self.mission.max_landing_sink_mps {
                let ground_sample = self
                    .world
                    .sample_ned(self.sim.state.pos_ned_m.x, self.sim.state.pos_ned_m.y);
                if ground_sample.on_prepared_surface || self.sim.spec.family.is_rotorcraft() {
                    self.landed_cleanly = true;
                }
            }
        }
        self.prev_on_ground = tel.on_ground;
        Ok(())
    }

    pub fn is_complete(&self) -> bool {
        if self.sim.state.crash.is_crashed() {
            return true;
        }
        let gates_done = self.next_gate_idx >= self.mission.gates.len();
        let air_done = self.sim.state.airborne_time_s >= self.mission.min_airborne_s;
        let hover_done = self.hover_hold_s >= self.mission.require_hover_hold_s;
        let land_done = !self.mission.require_landing
            || (self.landed_cleanly && self.sim.state.on_ground && self.sim.last_telemetry.ground_speed_kt < 20.0);
        gates_done && air_done && hover_done && land_done
    }

    pub fn evaluate_outcome(&self) -> MissionOutcome {
        let mut fail = None;
        if self.sim.state.crash.is_crashed() {
            fail = Some(format!("aircraft crash: {:?}", self.sim.state.crash));
        } else if self.next_gate_idx < self.mission.gates.len() {
            fail = Some(format!(
                "cleared {}/{} gates",
                self.next_gate_idx,
                self.mission.gates.len()
            ));
        } else if self.sim.state.airborne_time_s < self.mission.min_airborne_s {
            fail = Some(format!(
                "airborne time {:.1}s < required {:.1}s",
                self.sim.state.airborne_time_s, self.mission.min_airborne_s
            ));
        } else if self.hover_hold_s < self.mission.require_hover_hold_s {
            fail = Some(format!(
                "hover hold {:.1}s < required {:.1}s",
                self.hover_hold_s, self.mission.require_hover_hold_s
            ));
        } else if self.mission.require_landing && !self.landed_cleanly {
            fail = Some("required landing not completed on target surface".into());
        }

        let passed = fail.is_none();
        let score = if passed {
            let sink_bonus = (20.0 - self.max_touchdown_sink_mps * 4.0).clamp(0.0, 20.0) as u32;
            80 + sink_bonus
        } else {
            (self.next_gate_idx as u32 * 15).min(50)
        };

        MissionOutcome {
            mission_id: self.mission.id.clone(),
            aircraft_id: self.sim.spec.id.clone(),
            airport_icao: self.airport.icao.clone(),
            passed,
            score,
            gates_cleared: self.next_gate_idx,
            total_gates: self.mission.gates.len(),
            airborne_duration_s: self.sim.state.airborne_time_s,
            hover_hold_s: self.hover_hold_s,
            max_touchdown_sink_mps: self.max_touchdown_sink_mps,
            min_rotor_rpm_pct: self.min_rotor_rpm_pct,
            crash_reason: self.sim.state.crash,
            failure_reason: fail,
            route_samples_ned: self.route_samples_ned.clone(),
        }
    }

    pub fn save_checkpoint(&self) -> MissionCheckpoint {
        let mut ckpt = MissionCheckpoint {
            schema_version: 1,
            mission_id: self.mission.id.clone(),
            snapshot: self.sim.snapshot(),
            next_gate_idx: self.next_gate_idx,
            hover_hold_s: self.hover_hold_s,
            was_airborne: self.was_airborne,
            landed_cleanly: self.landed_cleanly,
            max_touchdown_sink_mps: self.max_touchdown_sink_mps,
            min_rotor_rpm_pct: self.min_rotor_rpm_pct,
            elapsed_s: self.elapsed_s,
            checkpoint_sha256: String::new(),
        };
        ckpt.checkpoint_sha256 = ckpt.compute_sha256();
        ckpt
    }

    pub fn restore_checkpoint(ckpt: &MissionCheckpoint, mission: MissionSpec) -> Result<Self, MissionError> {
        if ckpt.compute_sha256() != ckpt.checkpoint_sha256 {
            return Err(MissionError::CheckpointIntegrity(
                "checkpoint hash mismatch".into(),
            ));
        }
        let mut runner = Self::start(mission)?;
        runner
            .sim
            .restore_snapshot(&ckpt.snapshot)
            .map_err(|e| MissionError::CheckpointIntegrity(e.to_string()))?;
        runner.next_gate_idx = ckpt.next_gate_idx;
        runner.hover_hold_s = ckpt.hover_hold_s;
        runner.was_airborne = ckpt.was_airborne;
        runner.prev_on_ground = runner.sim.state.on_ground;
        runner.landed_cleanly = ckpt.landed_cleanly;
        runner.max_touchdown_sink_mps = ckpt.max_touchdown_sink_mps;
        runner.min_rotor_rpm_pct = ckpt.min_rotor_rpm_pct;
        runner.elapsed_s = ckpt.elapsed_s;
        Ok(runner)
    }
}

pub fn angle_diff_deg(target_deg: f64, current_deg: f64) -> f64 {
    wrap_pi((target_deg - current_deg).to_radians()).to_degrees()
}

pub fn heading_to_ned(from: DVec3, to: DVec3) -> f64 {
    let dn = to.x - from.x;
    let de = to.y - from.y;
    de.atan2(dn).to_degrees().rem_euclid(360.0)
}

fn canonicalize_json(v: &serde_json::Value) -> serde_json::Value {
    match v {
        serde_json::Value::Number(n) => {
            if let Some(f) = n.as_f64() {
                let q = (f * 1e7).round() as i64;
                serde_json::Value::Number(serde_json::Number::from(q))
            } else {
                v.clone()
            }
        }
        serde_json::Value::Array(arr) => {
            serde_json::Value::Array(arr.iter().map(canonicalize_json).collect())
        }
        serde_json::Value::Object(map) => {
            let mut out = serde_json::Map::new();
            for (k, val) in map {
                out.insert(k.clone(), canonicalize_json(val));
            }
            serde_json::Value::Object(out)
        }
        _ => v.clone(),
    }
}
