//! Shipped Pilot Operating Handbook (POH) / Rotorcraft Flight Manual (RFM) performance schedules,
//! cruise power settings, glide endurance tables, and rotorcraft Height-Velocity avoid envelopes.

use crate::schema::{AircraftFamily, AircraftSpec};
use serde::{Deserialize, Serialize};
use wd_math::AtmosphereState;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CruisePowerRow {
    pub pressure_alt_ft: f64,
    pub isa_temp_dev_c: f64,
    pub power_pct: f64,
    pub tas_kt: f64,
    pub fuel_flow_kgph: f64,
    pub endurance_hr: f64,
    pub range_nm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeightVelocityZonePoint {
    pub ias_kt: f64,
    pub avoid_floor_agl_ft: f64,
    pub avoid_ceiling_agl_ft: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EmergencyProcedureCard {
    pub title: String,
    pub best_glide_or_autorot_kt: f64,
    pub steps: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightManual {
    pub aircraft_id: String,
    pub best_glide_kt: f64,
    pub best_glide_ratio: f64,
    pub maneuvering_va_kt: f64,
    pub max_demonstrated_xwind_kt: f64,
    pub service_ceiling_ft: f64,
    pub cruise_table: Vec<CruisePowerRow>,
    pub hv_avoid_curve: Vec<HeightVelocityZonePoint>,
    pub emergency_cards: Vec<EmergencyProcedureCard>,
}

impl FlightManual {
    pub fn build_for_aircraft(spec: &AircraftSpec) -> Self {
        let fuel_usable_kg = spec.fuel.total_capacity_kg() * 0.94;
        let atm_model = AtmosphereState::default();

        let (best_glide_kt, glide_ratio, va_kt, xwind_kt, ceiling_ft, base_tas, base_pct) =
            match spec.family {
                AircraftFamily::Trainer => (68.0, 9.2, 99.0, 15.0, 14_000.0, 114.0, 75.0),
                AircraftFamily::Turboprop => (95.0, 13.8, 148.0, 22.0, 25_000.0, 178.0, 82.0),
                AircraftFamily::Glider => (52.0, 41.5, 92.0, 18.0, 28_000.0, 68.0, 0.0),
                AircraftFamily::RegionalJet => (175.0, 17.5, 235.0, 32.0, 41_000.0, 418.0, 85.0),
                AircraftFamily::LightRotorcraft => (58.0, 4.6, 85.0, 17.0, 14_000.0, 92.0, 76.0),
                AircraftFamily::UtilityRotorcraft => (70.0, 5.2, 110.0, 25.0, 20_000.0, 128.0, 80.0),
            };

        let mut cruise_table = Vec::new();
        for &alt_ft in &[2000.0, 6000.0, 10000.0, 14000.0, 20000.0, 28000.0] {
            if alt_ft > ceiling_ft {
                continue;
            }
            for &isa_dev in &[-10.0, 0.0, 15.0] {
                let mut local_atm = atm_model;
                local_atm.sea_level_temp_offset_k = isa_dev;
                let sample = local_atm.sample(alt_ft * 0.3048);
                let alt_frac = (alt_ft / ceiling_ft).clamp(0.0, 1.0);
                let tas_gain = 1.0 + alt_frac * 0.14 - (isa_dev.max(0.0) * 0.002);
                let pwr_pct = (base_pct * (1.0 - alt_frac * 0.18)).max(0.0);
                let tas_kt = (base_tas * tas_gain).min(spec.limits.vno_kt * 1.15);
                let ff_kgph = if spec.propulsion.max_fuel_flow_kgps <= 0.0 {
                    0.0
                } else {
                    spec.propulsion.max_fuel_flow_kgps
                        * 3600.0
                        * (pwr_pct / 100.0)
                        * sample.sigma.powf(0.45)
                };
                let endurance_hr = if ff_kgph > 0.1 {
                    (fuel_usable_kg / ff_kgph).min(12.0)
                } else {
                    0.0
                };
                cruise_table.push(CruisePowerRow {
                    pressure_alt_ft: alt_ft,
                    isa_temp_dev_c: isa_dev,
                    power_pct: pwr_pct,
                    tas_kt,
                    fuel_flow_kgph: ff_kgph,
                    endurance_hr,
                    range_nm: tas_kt * endurance_hr,
                });
            }
        }

        let hv_avoid_curve = if spec.family.is_rotorcraft() {
            vec![
                HeightVelocityZonePoint { ias_kt: 0.0, avoid_floor_agl_ft: 12.0, avoid_ceiling_agl_ft: 420.0 },
                HeightVelocityZonePoint { ias_kt: 15.0, avoid_floor_agl_ft: 25.0, avoid_ceiling_agl_ft: 340.0 },
                HeightVelocityZonePoint { ias_kt: 30.0, avoid_floor_agl_ft: 45.0, avoid_ceiling_agl_ft: 230.0 },
                HeightVelocityZonePoint { ias_kt: 45.0, avoid_floor_agl_ft: 85.0, avoid_ceiling_agl_ft: 135.0 },
            ]
        } else {
            Vec::new()
        };

        let emergency_cards = build_emergency_cards(spec, best_glide_kt);

        Self {
            aircraft_id: spec.id.clone(),
            best_glide_kt,
            best_glide_ratio: glide_ratio,
            maneuvering_va_kt: va_kt,
            max_demonstrated_xwind_kt: xwind_kt,
            service_ceiling_ft: ceiling_ft,
            cruise_table,
            hv_avoid_curve,
            emergency_cards,
        }
    }

    pub fn is_inside_hv_avoid_zone(&self, ias_kt: f64, agl_ft: f64) -> bool {
        if self.hv_avoid_curve.is_empty() || ias_kt >= 48.0 {
            return false;
        }
        let mut best_floor = 0.0;
        let mut best_ceil = 0.0;
        for pair in self.hv_avoid_curve.windows(2) {
            if ias_kt >= pair[0].ias_kt && ias_kt <= pair[1].ias_kt {
                let t = ((ias_kt - pair[0].ias_kt) / (pair[1].ias_kt - pair[0].ias_kt).max(0.1))
                    .clamp(0.0, 1.0);
                best_floor = pair[0].avoid_floor_agl_ft * (1.0 - t) + pair[1].avoid_floor_agl_ft * t;
                best_ceil = pair[0].avoid_ceiling_agl_ft * (1.0 - t) + pair[1].avoid_ceiling_agl_ft * t;
                return agl_ft >= best_floor && agl_ft <= best_ceil;
            }
        }
        let _ = (best_floor, best_ceil);
        false
    }

    /// Computes horizontal glide distance available (NM) from current height AGL in calm air.
    pub fn max_glide_range_nm(&self, agl_ft: f64) -> f64 {
        let horiz_ft = agl_ft.max(0.0) * self.best_glide_ratio;
        horiz_ft / 6076.115
    }
}

fn build_emergency_cards(spec: &AircraftSpec, best_glide_kt: f64) -> Vec<EmergencyProcedureCard> {
    if spec.family.is_rotorcraft() {
        vec![
            EmergencyProcedureCard {
                title: "Engine Failure / Autorotation Entry".into(),
                best_glide_or_autorot_kt: best_glide_kt,
                steps: vec![
                    "1. LOWER COLLECTIVE immediately to maintain rotor RPM 95-105%.".into(),
                    format!("2. ESTABLISH {:.0} KIAS steady autorotative glide.", best_glide_kt),
                    "3. ALIGN into wind toward flat landing area.".into(),
                    "4. FLARE at 50-70 ft AGL to arrest forward speed, cushion touchdown with remaining rotor inertia.".into(),
                ],
            },
            EmergencyProcedureCard {
                title: "Vortex Ring State (Settling With Power) Recovery".into(),
                best_glide_or_autorot_kt: 45.0,
                steps: vec![
                    "1. REDUCE COLLECTIVE slightly rather than pulling up.".into(),
                    "2. APPLY FORWARD CYCLIC (or lateral Vuichard exit) to gain airspeed >= 30 KIAS.".into(),
                    "3. RECOVER normal climb attitude once translational lift returns.".into(),
                ],
            },
        ]
    } else {
        vec![
            EmergencyProcedureCard {
                title: "Engine Failure In Flight".into(),
                best_glide_or_autorot_kt: best_glide_kt,
                steps: vec![
                    format!("1. PITCH FOR BEST GLIDE {:.0} KIAS immediately.", best_glide_kt),
                    "2. SELECT suitable landing field within gliding range.".into(),
                    "3. CHECK Fuel Selector BOTH, Mixture RICH, Ignition BOTH / Restart if altitude permits.".into(),
                    "4. SQUAWK 7700 and execute flaps on final once field is assured.".into(),
                ],
            },
            EmergencyProcedureCard {
                title: "Rejected Takeoff / Brake Heat Watch".into(),
                best_glide_or_autorot_kt: 0.0,
                steps: vec![
                    "1. THROTTLE IDLE immediately.".into(),
                    "2. APPLY maximum wheel braking and aerodynamic backpressure.".into(),
                    "3. CLEAR runway and inspect brake disk temperatures (< 300 C nominal).".into(),
                ],
            },
        ]
    }
}
