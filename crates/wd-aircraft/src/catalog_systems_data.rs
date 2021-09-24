//! Per-aircraft structured checklists, electrical circuit-breaker loads, and blade-element station tables.

use crate::schema::{AircraftFamily, AircraftSpec};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BreakerLoadSpec {
    pub circuit_name: String,
    pub bus_name: String,
    pub rating_amps: f64,
    pub nominal_draw_amps: f64,
    pub essential_on_battery: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RotorBladeStation {
    pub radial_fraction: f64,
    pub chord_m: f64,
    pub geometric_twist_deg: f64,
    pub thickness_pct: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AircraftPhaseChecklist {
    pub phase_name: String,
    pub challenge_response: Vec<(String, String)>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AircraftSystemsDossier {
    pub aircraft_id: String,
    pub breakers: Vec<BreakerLoadSpec>,
    pub blade_stations: Vec<RotorBladeStation>,
    pub phase_checklists: Vec<AircraftPhaseChecklist>,
}

pub fn build_aircraft_systems_dossier(spec: &AircraftSpec) -> AircraftSystemsDossier {
    let breakers = build_breaker_schedule(spec);
    let blade_stations = build_blade_stations(spec);
    let phase_checklists = build_phase_checklists(spec);

    AircraftSystemsDossier {
        aircraft_id: spec.id.clone(),
        breakers,
        blade_stations,
        phase_checklists,
    }
}

fn build_breaker_schedule(spec: &AircraftSpec) -> Vec<BreakerLoadSpec> {
    let mut b = vec![
        BreakerLoadSpec {
            circuit_name: "PFD / AHRS / ADC".into(),
            bus_name: "Essential".into(),
            rating_amps: 10.0,
            nominal_draw_amps: 4.5,
            essential_on_battery: true,
        },
        BreakerLoadSpec {
            circuit_name: "COM1 / NAV1 / XPDR".into(),
            bus_name: "Avionics".into(),
            rating_amps: 15.0,
            nominal_draw_amps: spec.electrical.avionics_load_amps * 0.5,
            essential_on_battery: true,
        },
        BreakerLoadSpec {
            circuit_name: "Landing / Taxi / Strobe".into(),
            bus_name: "Main".into(),
            rating_amps: 20.0,
            nominal_draw_amps: spec.electrical.lights_load_amps,
            essential_on_battery: false,
        },
        BreakerLoadSpec {
            circuit_name: "Pitot & Stall Heat".into(),
            bus_name: "Main".into(),
            rating_amps: 15.0,
            nominal_draw_amps: 8.5,
            essential_on_battery: false,
        },
    ];
    if spec.aero.has_retractable_gear {
        b.push(BreakerLoadSpec {
            circuit_name: "Hydraulic Gear Pack".into(),
            bus_name: "Main".into(),
            rating_amps: 25.0,
            nominal_draw_amps: 12.0,
            essential_on_battery: false,
        });
    }
    if spec.family.is_rotorcraft() {
        b.push(BreakerLoadSpec {
            circuit_name: "Rotor Governor & SAS".into(),
            bus_name: "Essential".into(),
            rating_amps: 10.0,
            nominal_draw_amps: 3.8,
            essential_on_battery: true,
        });
    }
    b
}

fn build_blade_stations(spec: &AircraftSpec) -> Vec<RotorBladeStation> {
    let chord_ref = spec
        .rotor
        .as_ref()
        .map(|r| r.blade_chord_m)
        .unwrap_or(0.16);
    let mut stations = Vec::with_capacity(8);
    for i in 1..=8 {
        let r = 0.20 + (i as f64 - 1.0) * 0.11;
        // Standard linear washout twist (-8 deg root -> tip) + taper near tip
        let twist = 4.0 - r * 12.0;
        let taper = if r > 0.85 { 0.82 } else { 1.0 };
        stations.push(RotorBladeStation {
            radial_fraction: r,
            chord_m: chord_ref * taper,
            geometric_twist_deg: twist,
            thickness_pct: 15.0 - r * 6.0,
        });
    }
    stations
}

fn build_phase_checklists(spec: &AircraftSpec) -> Vec<AircraftPhaseChecklist> {
    let mut phases = vec![
        AircraftPhaseChecklist {
            phase_name: "Preflight & Interior".into(),
            challenge_response: vec![
                ("W&B and Fuel Quantity".into(), "VERIFIED WITHIN ENVELOPE".into()),
                ("Master Battery Switch".into(), "ON, VOLTS NOMINAL".into()),
                ("Flight Controls".into(), "FREE AND CORRECT".into()),
            ],
        },
        AircraftPhaseChecklist {
            phase_name: "Before Takeoff".into(),
            challenge_response: vec![
                ("Altimeter Kollsman".into(), "SET TO ATIS".into()),
                ("Pitot Heat".into(), "ON FOR DEPARTURE".into()),
                (
                    if spec.family.is_rotorcraft() {
                        "Rotor Governor & RPM".into()
                    } else {
                        "Flaps & Pitch Trim".into()
                    },
                    if spec.family.is_rotorcraft() {
                        "100% GREEN ARC".into()
                    } else {
                        "SET FOR TAKEOFF".into()
                    },
                ),
            ],
        },
        AircraftPhaseChecklist {
            phase_name: "Before Landing".into(),
            challenge_response: vec![
                (
                    if spec.aero.has_retractable_gear {
                        "Landing Gear".into()
                    } else {
                        "Skids / Fixed Gear".into()
                    },
                    "DOWN & CLEAR".into(),
                ),
                ("Parking Brake".into(), "RELEASED".into()),
                (
                    "Approach Speed Target".into(),
                    format!("{:.0} KIAS", (spec.limits.vs0_kt * 1.3).max(48.0)),
                ),
            ],
        },
    ];
    if spec.family == AircraftFamily::Glider {
        phases.push(AircraftPhaseChecklist {
            phase_name: "Glider Aerotow / Winch Hookup".into(),
            challenge_response: vec![
                ("Tow Release Cable Check".into(), "TESTED & LOCKED".into()),
                ("Spoilers / Dive Brakes".into(), "CLOSED & LOCKED".into()),
            ],
        });
    }
    phases
}
