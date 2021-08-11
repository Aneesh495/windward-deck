//! Deterministic 120 Hz flight recorder, RLE input replay, and state hash verification.

use crate::binding::ControlError;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::path::Path;
use wd_aircraft::get_aircraft_by_id;
use wd_sim::{ControlInputs, FlightSimulator, SimSnapshot, TerrainSurfaceQuery};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayFrameDelta {
    pub repeat_ticks: u32,
    pub inputs: ControlInputs,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightReplay {
    pub schema_version: u32,
    pub private_local_only: bool,
    pub aircraft_id: String,
    pub airport_icao: String,
    pub initial_snapshot: SimSnapshot,
    pub frames: Vec<ReplayFrameDelta>,
    pub keyframes: Vec<(u64, SimSnapshot)>,
    pub total_ticks: u64,
    pub final_state_sha256: String,
    pub recording_sha256: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayReport {
    pub total_ticks: u64,
    pub duration_s: f64,
    pub expected_final_sha256: String,
    pub replayed_final_sha256: String,
    pub deterministic_match: bool,
    pub max_pos_diff_m: f64,
}

impl FlightReplay {
    pub fn compute_recording_sha256(&self) -> String {
        let val = serde_json::to_value(&(
            &self.aircraft_id,
            &self.airport_icao,
            &self.initial_snapshot,
            &self.frames,
            self.total_ticks,
            &self.final_state_sha256,
        ))
        .unwrap_or_default();
        let canon = canonicalize_json_num(&val);
        let bytes = serde_json::to_vec(&canon).unwrap_or_default();
        let d = Sha256::digest(&bytes);
        d.iter().map(|b| format!("{:02x}", b)).collect()
    }

    pub fn verify_and_replay(&self, terrain: &dyn TerrainSurfaceQuery) -> Result<ReplayReport, ControlError> {
        let expected_rec_hash = self.compute_recording_sha256();
        if expected_rec_hash != self.recording_sha256 {
            return Err(ControlError::ReplayIntegrity(
                "recording_sha256 does not match replay payload".into(),
            ));
        }
        let spec = get_aircraft_by_id(&self.aircraft_id)
            .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;
        let mut sim = FlightSimulator::new(
            spec,
            self.initial_snapshot.profile,
            self.initial_snapshot.atmosphere,
            self.initial_snapshot.wind.clone(),
            42,
        )
        .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;
        sim.restore_snapshot(&self.initial_snapshot)
            .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;

        let mut replayed_ticks = 0u64;
        for chunk in &self.frames {
            for _ in 0..chunk.repeat_ticks {
                sim.step_fixed(&chunk.inputs, terrain)
                    .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;
                replayed_ticks += 1;
            }
        }
        if replayed_ticks != self.total_ticks {
            return Err(ControlError::ReplayIntegrity(format!(
                "tick count mismatch: replayed {}, expected {}",
                replayed_ticks, self.total_ticks
            )));
        }

        let replayed_hash = SimSnapshot::compute_hash(&sim.state, &self.aircraft_id);
        let deterministic_match = replayed_hash == self.final_state_sha256;
        Ok(ReplayReport {
            total_ticks: replayed_ticks,
            duration_s: replayed_ticks as f64 * wd_sim::FIXED_SIM_DT,
            expected_final_sha256: self.final_state_sha256.clone(),
            replayed_final_sha256: replayed_hash,
            deterministic_match,
            max_pos_diff_m: if deterministic_match { 0.0 } else { f64::INFINITY },
        })
    }

    pub fn save_private_local(&self, path: &Path) -> Result<(), ControlError> {
        let json = serde_json::to_string_pretty(self).map_err(|e| ControlError::Io(e.to_string()))?;
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| ControlError::Io(e.to_string()))?;
        }
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, json).map_err(|e| ControlError::Io(e.to_string()))?;
        std::fs::rename(&tmp, path).map_err(|e| ControlError::Io(e.to_string()))?;
        Ok(())
    }

    pub fn load_private_local(path: &Path) -> Result<Self, ControlError> {
        let text = std::fs::read_to_string(path).map_err(|e| ControlError::Io(e.to_string()))?;
        serde_json::from_str(&text).map_err(|e| ControlError::Io(e.to_string()))
    }

    /// Reconstructs an exact `FlightSimulator` state at `target_tick` using nearest RLE keyframe.
    pub fn seek_to_tick(
        &self,
        target_tick: u64,
        terrain: &dyn TerrainSurfaceQuery,
    ) -> Result<FlightSimulator, ControlError> {
        let clamped_target = target_tick.min(self.total_ticks);
        let spec = get_aircraft_by_id(&self.aircraft_id)
            .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;
        let mut sim = FlightSimulator::new(
            spec,
            self.initial_snapshot.profile,
            self.initial_snapshot.atmosphere,
            self.initial_snapshot.wind.clone(),
            42,
        )
        .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;

        // Find highest keyframe <= clamped_target
        let mut start_tick = 0u64;
        let mut start_snap = &self.initial_snapshot;
        for (kf_tick, kf_snap) in &self.keyframes {
            if *kf_tick <= clamped_target && *kf_tick >= start_tick {
                start_tick = *kf_tick;
                start_snap = kf_snap;
            }
        }
        sim.restore_snapshot(start_snap)
            .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;

        let mut cursor = 0u64;
        for chunk in &self.frames {
            let chunk_end = cursor + chunk.repeat_ticks as u64;
            if chunk_end <= start_tick {
                cursor = chunk_end;
                continue;
            }
            let from = start_tick.saturating_sub(cursor);
            let to = clamped_target.min(chunk_end).saturating_sub(cursor);
            for _ in from..to {
                sim.step_fixed(&chunk.inputs, terrain)
                    .map_err(|e| ControlError::ReplayIntegrity(e.to_string()))?;
            }
            cursor = chunk_end;
            if cursor >= clamped_target {
                break;
            }
        }
        Ok(sim)
    }
}

fn canonicalize_json_num(v: &serde_json::Value) -> serde_json::Value {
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
            serde_json::Value::Array(arr.iter().map(canonicalize_json_num).collect())
        }
        serde_json::Value::Object(map) => {
            let mut out = serde_json::Map::new();
            for (k, val) in map {
                out.insert(k.clone(), canonicalize_json_num(val));
            }
            serde_json::Value::Object(out)
        }
        _ => v.clone(),
    }
}

pub struct FlightRecorder {
    airport_icao: String,
    initial_snapshot: SimSnapshot,
    frames: Vec<ReplayFrameDelta>,
    keyframes: Vec<(u64, SimSnapshot)>,
    total_ticks: u64,
}

impl FlightRecorder {
    pub fn start(airport_icao: impl Into<String>, sim: &FlightSimulator) -> Self {
        Self {
            airport_icao: airport_icao.into(),
            initial_snapshot: sim.snapshot(),
            frames: Vec::new(),
            keyframes: Vec::new(),
            total_ticks: 0,
        }
    }

    pub fn record_tick(&mut self, inputs: &ControlInputs, sim: &FlightSimulator) {
        if let Some(last) = self.frames.last_mut() {
            if &last.inputs == inputs && last.repeat_ticks < u32::MAX {
                last.repeat_ticks += 1;
            } else {
                self.frames.push(ReplayFrameDelta {
                    repeat_ticks: 1,
                    inputs: *inputs,
                });
            }
        } else {
            self.frames.push(ReplayFrameDelta {
                repeat_ticks: 1,
                inputs: *inputs,
            });
        }
        self.total_ticks += 1;
        if self.total_ticks % 240 == 0 {
            self.keyframes.push((self.total_ticks, sim.snapshot()));
        }
    }

    pub fn finish(self, sim: &FlightSimulator) -> FlightReplay {
        let final_hash = SimSnapshot::compute_hash(&sim.state, &sim.spec.id);
        let mut replay = FlightReplay {
            schema_version: 1,
            private_local_only: true,
            aircraft_id: sim.spec.id.clone(),
            airport_icao: self.airport_icao,
            initial_snapshot: self.initial_snapshot,
            frames: self.frames,
            keyframes: self.keyframes,
            total_ticks: self.total_ticks,
            final_state_sha256: final_hash,
            recording_sha256: String::new(),
        };
        replay.recording_sha256 = replay.compute_recording_sha256();
        replay
    }
}
