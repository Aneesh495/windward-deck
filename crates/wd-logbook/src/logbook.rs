//! Hash-chained FAA-style Pilot Logbook, hours breakdown, and atomic local persistence.

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::path::Path;
use wd_aircraft::AircraftFamily;
use wd_missions::MissionOutcome;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LogbookEntry {
    pub entry_index: u64,
    pub timestamp_utc: String,
    pub aircraft_id: String,
    pub family: AircraftFamily,
    pub departure_icao: String,
    pub arrival_icao: String,
    pub duration_hours: f64,
    pub rotorcraft_hours: f64,
    pub cross_country_hours: f64,
    pub instrument_approaches: u32,
    pub day_landings: u32,
    pub night_landings: u32,
    pub max_crosswind_kt: f64,
    pub mission_id: Option<String>,
    pub remarks: String,
    pub prev_hash: String,
    pub entry_hash: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LogbookTotals {
    pub total_hours: f64,
    pub pic_hours: f64,
    pub rotorcraft_hours: f64,
    pub glider_hours: f64,
    pub turbine_hours: f64,
    pub total_landings: u32,
    pub night_landings: u32,
    pub instrument_approaches: u32,
    pub hours_by_aircraft: BTreeMap<String, f64>,
    pub visited_airports: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PilotLogbook {
    pub schema_version: u32,
    pub pilot_name: String,
    pub certificate_number: String,
    pub entries: Vec<LogbookEntry>,
}

impl PilotLogbook {
    pub fn new(pilot_name: impl Into<String>, certificate_number: impl Into<String>) -> Self {
        Self {
            schema_version: 1,
            pilot_name: pilot_name.into(),
            certificate_number: certificate_number.into(),
            entries: Vec::new(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn append_flight(
        &mut self,
        aircraft_id: &str,
        family: AircraftFamily,
        dep_icao: &str,
        arr_icao: &str,
        duration_s: f64,
        is_night: bool,
        approaches: u32,
        crosswind_kt: f64,
        mission_id: Option<&str>,
        remarks: impl Into<String>,
    ) -> &LogbookEntry {
        let idx = self.entries.len() as u64 + 1;
        let prev = self
            .entries
            .last()
            .map(|e| e.entry_hash.clone())
            .unwrap_or_else(|| "0".repeat(64));
        let hrs = (duration_s.max(0.0) / 3600.0).max(0.01);
        let rotor_hrs = if family.is_rotorcraft() { hrs } else { 0.0 };
        let xc_hrs = if dep_icao != arr_icao { hrs } else { 0.0 };

        let mut entry = LogbookEntry {
            entry_index: idx,
            timestamp_utc: chrono::Utc::now().to_rfc3339(),
            aircraft_id: aircraft_id.into(),
            family,
            departure_icao: dep_icao.into(),
            arrival_icao: arr_icao.into(),
            duration_hours: hrs,
            rotorcraft_hours: rotor_hrs,
            cross_country_hours: xc_hrs,
            instrument_approaches: approaches,
            day_landings: if is_night { 0 } else { 1 },
            night_landings: if is_night { 1 } else { 0 },
            max_crosswind_kt: crosswind_kt,
            mission_id: mission_id.map(|s| s.to_string()),
            remarks: remarks.into(),
            prev_hash: prev,
            entry_hash: String::new(),
        };
        entry.entry_hash = compute_entry_hash(&entry);
        self.entries.push(entry);
        self.entries.last().unwrap()
    }

    pub fn record_mission_outcome(&mut self, outcome: &MissionOutcome, family: AircraftFamily) {
        self.append_flight(
            &outcome.aircraft_id,
            family,
            &outcome.airport_icao,
            &outcome.airport_icao,
            outcome.airborne_duration_s.max(60.0),
            false,
            1,
            8.0,
            Some(&outcome.mission_id),
            format!("Mission score {} (passed={})", outcome.score, outcome.passed),
        );
    }

    pub fn verify_hash_chain(&self) -> Result<(), String> {
        let mut expected_prev = "0".repeat(64);
        for (i, e) in self.entries.iter().enumerate() {
            if e.entry_index != (i as u64 + 1) {
                return Err(format!("logbook index gap at {}", e.entry_index));
            }
            if e.prev_hash != expected_prev {
                return Err(format!("logbook prev_hash break at entry {}", e.entry_index));
            }
            if compute_entry_hash(e) != e.entry_hash {
                return Err(format!("logbook tampered hash at entry {}", e.entry_index));
            }
            expected_prev = e.entry_hash.clone();
        }
        Ok(())
    }

    pub fn totals(&self) -> LogbookTotals {
        let mut total_hours = 0.0;
        let mut rotor_hours = 0.0;
        let mut glider_hours = 0.0;
        let mut turbine_hours = 0.0;
        let mut day_ldg = 0u32;
        let mut night_ldg = 0u32;
        let mut approaches = 0u32;
        let mut by_ac: BTreeMap<String, f64> = BTreeMap::new();
        let mut airports: Vec<String> = Vec::new();

        for e in &self.entries {
            total_hours += e.duration_hours;
            rotor_hours += e.rotorcraft_hours;
            if e.family == AircraftFamily::Glider {
                glider_hours += e.duration_hours;
            }
            if matches!(
                e.family,
                AircraftFamily::Turboprop | AircraftFamily::RegionalJet | AircraftFamily::UtilityRotorcraft
            ) {
                turbine_hours += e.duration_hours;
            }
            day_ldg += e.day_landings;
            night_ldg += e.night_landings;
            approaches += e.instrument_approaches;
            *by_ac.entry(e.aircraft_id.clone()).or_insert(0.0) += e.duration_hours;
            for icao in [&e.departure_icao, &e.arrival_icao] {
                if !airports.contains(icao) {
                    airports.push(icao.clone());
                }
            }
        }

        LogbookTotals {
            total_hours,
            pic_hours: total_hours,
            rotorcraft_hours: rotor_hours,
            glider_hours,
            turbine_hours,
            total_landings: day_ldg + night_ldg,
            night_landings: night_ldg,
            instrument_approaches: approaches,
            hours_by_aircraft: by_ac,
            visited_airports: airports,
        }
    }

    pub fn save_atomic(&self, path: &Path) -> Result<(), String> {
        let json = serde_json::to_string_pretty(self).map_err(|e| e.to_string())?;
        if let Some(p) = path.parent() {
            std::fs::create_dir_all(p).map_err(|e| e.to_string())?;
        }
        let tmp = path.with_extension("logbook.tmp");
        std::fs::write(&tmp, json).map_err(|e| e.to_string())?;
        std::fs::rename(&tmp, path).map_err(|e| e.to_string())?;
        Ok(())
    }

    pub fn load_verified(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let lb: Self = serde_json::from_str(&text).map_err(|e| e.to_string())?;
        lb.verify_hash_chain()?;
        Ok(lb)
    }
}

fn compute_entry_hash(e: &LogbookEntry) -> String {
    let mut copy = e.clone();
    copy.entry_hash.clear();
    let payload = format!(
        "{}|{}|{}|{}|{}|{:.6}|{:.6}|{}|{}|{}",
        copy.entry_index,
        copy.timestamp_utc,
        copy.aircraft_id,
        copy.departure_icao,
        copy.arrival_icao,
        copy.duration_hours,
        copy.rotorcraft_hours,
        copy.day_landings + copy.night_landings,
        copy.remarks,
        copy.prev_hash
    );
    let d = Sha256::digest(payload.as_bytes());
    d.iter().map(|b| format!("{:02x}", b)).collect()
}
