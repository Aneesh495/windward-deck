//! Interactive aircraft checklists with live simulation-state auto-verification.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_sim::{ControlInputs, RigidBodyState, SimTelemetry};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChecklistPhase {
    PreflightAndStart,
    BeforeTakeoff,
    ApproachAndLanding,
    HelicopterHoverAndAutorot,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChecklistItem {
    pub id: String,
    pub label: String,
    pub target_hint: String,
    pub verified: bool,
    pub manual_override: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChecklistState {
    pub phase: ChecklistPhase,
    pub items: Vec<ChecklistItem>,
}

impl ChecklistState {
    pub fn for_aircraft(spec: &AircraftSpec, phase: ChecklistPhase) -> Self {
        let items = match (spec.family.is_rotorcraft(), phase) {
            (false, ChecklistPhase::PreflightAndStart) => vec![
                item("bat", "Master Battery", "ON"),
                item("av", "Avionics Master", "ON"),
                item("mix", "Mixture / Condition", "RICH / RUN"),
                item("pbrk", "Parking Brake", "SET"),
                item("eng", "Engine Running", "IDLE"),
            ],
            (false, ChecklistPhase::BeforeTakeoff) => vec![
                item("flp", "Takeoff Flaps", "SET (0-20 deg)"),
                item("trim", "Pitch Trim", "TAKEOFF"),
                item("brk", "Parking Brake", "RELEASED"),
                item("fuel", "Fuel Quantity", "CHECKED"),
            ],
            (false, ChecklistPhase::ApproachAndLanding) => vec![
                item("gear", "Landing Gear", "DOWN & GREEN"),
                item("flp_ldg", "Approach Flaps", "AS REQUIRED"),
                item("spd", "Approach Speed", "STABILIZED"),
            ],
            (true, _) => vec![
                item("bat", "Master Battery & Avionics", "ON"),
                item("gov", "Rotor Governor", "ENGAGED"),
                item("rrpm", "Main Rotor RPM", "95 - 105%"),
                item("col", "Collective / Skids", "CHECKED"),
            ],
            (false, ChecklistPhase::HelicopterHoverAndAutorot) => vec![
                item("bat", "Master Battery", "ON"),
            ],
        };
        Self { phase, items }
    }

    /// Evaluates checklist completion directly against live simulator state and inputs.
    pub fn update_from_sim(
        &mut self,
        spec: &AircraftSpec,
        state: &RigidBodyState,
        tel: &SimTelemetry,
        inputs: &ControlInputs,
    ) {
        for it in &mut self.items {
            let auto_ok = match it.id.as_str() {
                "bat" => inputs.master_battery && state.bus_volts > 8.0,
                "av" => inputs.avionics_master,
                "mix" => inputs.mixture > 0.7 || spec.propulsion.kind == wd_aircraft::EngineKind::UnpoweredGlider,
                "pbrk" => inputs.parking_brake,
                "eng" => !state.on_ground || state.engine_spool > 0.08 || spec.propulsion.kind == wd_aircraft::EngineKind::UnpoweredGlider,
                "flp" => state.flaps_actual <= 0.65,
                "trim" => inputs.trim_pitch.abs() <= 0.5,
                "brk" => !inputs.parking_brake,
                "fuel" => tel.fuel_remaining_kg > 0.0 || spec.fuel.total_capacity_kg() == 0.0,
                "gear" => !spec.aero.has_retractable_gear || state.gear_actual > 0.95,
                "flp_ldg" => state.flaps_actual >= 0.25 || spec.aero.flap_detents_deg.is_empty(),
                "spd" => tel.ias_kt < spec.limits.vfe_kt.max(180.0),
                "gov" => inputs.rotor_governor,
                "rrpm" => tel.rotor_rpm_pct >= 90.0 && tel.rotor_rpm_pct <= 108.0,
                "col" => inputs.collective >= 0.0,
                _ => false,
            };
            it.verified = auto_ok || it.manual_override;
        }
    }

    pub fn completion_fraction(&self) -> f32 {
        if self.items.is_empty() {
            return 1.0;
        }
        let done = self.items.iter().filter(|i| i.verified).count();
        done as f32 / self.items.len() as f32
    }
}

fn item(id: &str, label: &str, hint: &str) -> ChecklistItem {
    ChecklistItem {
        id: id.into(),
        label: label.into(),
        target_hint: hint.into(),
        verified: false,
        manual_override: false,
    }
}
