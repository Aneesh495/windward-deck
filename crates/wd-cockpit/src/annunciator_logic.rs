//! Prioritized Crew Alerting System (CAS) Master Warning / Caution / Advisory manager.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_sim::{RigidBodyState, SimTelemetry, SystemsEffects};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CasSeverity {
    Advisory,
    Caution,
    Warning,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CasMessage {
    pub code: String,
    pub text: String,
    pub severity: CasSeverity,
    pub acknowledged: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CasManager {
    pub messages: Vec<CasMessage>,
    pub master_warning_lit: bool,
    pub master_caution_lit: bool,
}

impl CasManager {
    pub fn acknowledge_all(&mut self) {
        for m in &mut self.messages {
            m.acknowledged = true;
        }
        self.master_warning_lit = false;
        self.master_caution_lit = false;
    }

    pub fn update(
        &mut self,
        spec: &AircraftSpec,
        state: &RigidBodyState,
        tel: &SimTelemetry,
        sys: Option<&SystemsEffects>,
    ) {
        let prev_ack: Vec<String> = self
            .messages
            .iter()
            .filter(|m| m.acknowledged)
            .map(|m| m.code.clone())
            .collect();

        let mut next = Vec::new();
        let push = |list: &mut Vec<CasMessage>, code: &str, text: &str, severity: CasSeverity| {
            let ack = prev_ack.iter().any(|c| c == code);
            list.push(CasMessage {
                code: code.into(),
                text: text.into(),
                severity,
                acknowledged: ack,
            });
        };

        if tel.stall_warning {
            push(&mut next, "STALL", "AOA STALL WARNING", CasSeverity::Warning);
        }
        if tel.vrs_warning {
            push(&mut next, "VRS", "VORTEX RING STATE", CasSeverity::Warning);
        }
        if tel.low_rotor_rpm_warning {
            push(&mut next, "LOW_RRPM", "LOW ROTOR RPM", CasSeverity::Warning);
        }
        if tel.overspeed_warning {
            push(&mut next, "OVSPD", "OVERSPEED VNE/VMO", CasSeverity::Warning);
        }
        if state.bus_volts < 22.0 && state.bus_volts > 0.5 {
            push(&mut next, "LOW_VOLT", "MAIN BUS LOW VOLTS", CasSeverity::Caution);
        }
        if state.total_fuel_kg() < spec.fuel.total_capacity_kg() * 0.12 && spec.fuel.total_capacity_kg() > 1.0 {
            push(&mut next, "LOW_FUEL", "FUEL QUANTITY LOW", CasSeverity::Caution);
        }
        if let Some(fx) = sys {
            if fx.ice_annunciator {
                push(&mut next, "ICE", "AIRFRAME / CARB ICE DETECTED", CasSeverity::Caution);
            }
            if fx.fuel_imbalance_alert {
                push(&mut next, "FUEL_IMBAL", "L/R FUEL TANK IMBALANCE", CasSeverity::Caution);
            }
            if fx.pitot_frozen_ias_kt.is_some() {
                push(&mut next, "PITOT_ICE", "PITOT TUBE OBSTRUCTED", CasSeverity::Caution);
            }
        }
        if !tel.on_ground && state.gear_actual > 0.5 && tel.ias_kt > spec.limits.vno_kt * 0.85 {
            push(&mut next, "GEAR_EXT", "LANDING GEAR EXTENDED", CasSeverity::Advisory);
        }

        next.sort_by(|a, b| b.severity.cmp(&a.severity));
        self.master_warning_lit = next
            .iter()
            .any(|m| m.severity == CasSeverity::Warning && !m.acknowledged);
        self.master_caution_lit = next
            .iter()
            .any(|m| m.severity == CasSeverity::Caution && !m.acknowledged);
        self.messages = next;
    }
}
