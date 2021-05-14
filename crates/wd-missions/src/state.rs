//! Campaign progression, mission status, and error types.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;
use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum MissionError {
    #[error("unknown mission id '{0}'")]
    UnknownMission(String),
    #[error("invalid mission definition '{0}': {1}")]
    InvalidMission(String, String),
    #[error("checkpoint integrity failure: {0}")]
    CheckpointIntegrity(String),
    #[error("io error: {0}")]
    Io(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MissionStatus {
    #[default]
    NotStarted,
    InProgress,
    Completed,
    Failed,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionRecord {
    pub mission_id: String,
    pub best_score: u32,
    pub attempts: u32,
    pub completions: u32,
    pub last_airborne_s: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct CampaignProgress {
    pub schema_version: u32,
    pub records: BTreeMap<String, MissionRecord>,
    pub total_flight_hours: f64,
}

impl CampaignProgress {
    pub fn new() -> Self {
        Self {
            schema_version: 1,
            records: BTreeMap::new(),
            total_flight_hours: 0.0,
        }
    }

    pub fn record_attempt(&mut self, mission_id: &str, passed: bool, score: u32, airborne_s: f64) {
        let entry = self.records.entry(mission_id.to_string()).or_insert(MissionRecord {
            mission_id: mission_id.to_string(),
            best_score: 0,
            attempts: 0,
            completions: 0,
            last_airborne_s: 0.0,
        });
        entry.attempts += 1;
        entry.last_airborne_s = airborne_s;
        if passed {
            entry.completions += 1;
            entry.best_score = entry.best_score.max(score);
        }
        self.total_flight_hours += airborne_s / 3600.0;
    }

    pub fn save_atomic(&self, path: &Path) -> Result<(), MissionError> {
        let json = serde_json::to_string_pretty(self).map_err(|e| MissionError::Io(e.to_string()))?;
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| MissionError::Io(e.to_string()))?;
        }
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, json).map_err(|e| MissionError::Io(e.to_string()))?;
        std::fs::rename(&tmp, path).map_err(|e| MissionError::Io(e.to_string()))?;
        Ok(())
    }

    pub fn load(path: &Path) -> Result<Self, MissionError> {
        let text = std::fs::read_to_string(path).map_err(|e| MissionError::Io(e.to_string()))?;
        serde_json::from_str(&text).map_err(|e| MissionError::Io(e.to_string()))
    }
}
