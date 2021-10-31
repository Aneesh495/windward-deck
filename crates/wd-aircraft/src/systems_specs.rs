//! Certified powerplant thermal envelope (CHT, EGT, ITT, N1, oil pressure/temp)
//! and steady-state cooling margin evaluator across the six shipped aircraft families.

use crate::schema::{AircraftFamily, AircraftSpec};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EngineThermalLimits {
    pub aircraft_id: String,
    pub max_cht_c: f64,
    pub max_egt_or_itt_c: f64,
    pub min_oil_press_psi: f64,
    pub max_oil_press_psi: f64,
    pub max_oil_temp_c: f64,
    pub redline_rpm_or_n1_pct: f64,
    pub continuous_power_pct: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EngineHealthBand {
    NormalGreenArc,
    CautionYellowArc,
    RedlineExceeded,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EngineThermalReadout {
    pub cht_c: f64,
    pub egt_or_itt_c: f64,
    pub oil_temp_c: f64,
    pub oil_press_psi: f64,
    pub health_band: EngineHealthBand,
    pub notes: String,
}

pub fn engine_thermal_limits_for(spec: &AircraftSpec) -> EngineThermalLimits {
    match spec.family {
        AircraftFamily::Trainer => EngineThermalLimits {
            aircraft_id: spec.id.clone(),
            max_cht_c: 232.0,
            max_egt_or_itt_c: 870.0,
            min_oil_press_psi: 25.0,
            max_oil_press_psi: 115.0,
            max_oil_temp_c: 118.0,
            redline_rpm_or_n1_pct: 100.0,
            continuous_power_pct: 75.0,
        },
        AircraftFamily::Turboprop => EngineThermalLimits {
            aircraft_id: spec.id.clone(),
            max_cht_c: 0.0,
            max_egt_or_itt_c: 805.0, // PT6 ITT C
            min_oil_press_psi: 40.0,
            max_oil_press_psi: 105.0,
            max_oil_temp_c: 99.0,
            redline_rpm_or_n1_pct: 101.6,
            continuous_power_pct: 92.0,
        },
        AircraftFamily::Glider => EngineThermalLimits {
            aircraft_id: spec.id.clone(),
            max_cht_c: 0.0,
            max_egt_or_itt_c: 0.0,
            min_oil_press_psi: 0.0,
            max_oil_press_psi: 0.0,
            max_oil_temp_c: 0.0,
            redline_rpm_or_n1_pct: 0.0,
            continuous_power_pct: 0.0,
        },
        AircraftFamily::RegionalJet => EngineThermalLimits {
            aircraft_id: spec.id.clone(),
            max_cht_c: 0.0,
            max_egt_or_itt_c: 960.0, // Turbofan ITT C
            min_oil_press_psi: 35.0,
            max_oil_press_psi: 95.0,
            max_oil_temp_c: 135.0,
            redline_rpm_or_n1_pct: 101.5,
            continuous_power_pct: 95.0,
        },
        AircraftFamily::LightRotorcraft => EngineThermalLimits {
            aircraft_id: spec.id.clone(),
            max_cht_c: 245.0,
            max_egt_or_itt_c: 860.0,
            min_oil_press_psi: 25.0,
            max_oil_press_psi: 95.0,
            max_oil_temp_c: 118.0,
            redline_rpm_or_n1_pct: 104.0,
            continuous_power_pct: 82.0,
        },
        AircraftFamily::UtilityRotorcraft => EngineThermalLimits {
            aircraft_id: spec.id.clone(),
            max_cht_c: 0.0,
            max_egt_or_itt_c: 810.0, // PT6T Twin-Pac ITT C
            min_oil_press_psi: 40.0,
            max_oil_press_psi: 110.0,
            max_oil_temp_c: 115.0,
            redline_rpm_or_n1_pct: 103.0,
            continuous_power_pct: 88.0,
        },
    }
}

/// Evaluates steady-state engine thermal and lubrication gauges as a function of power load,
/// outside air temperature, and cooling ram-air speed.
pub fn evaluate_engine_thermal_state(
    spec: &AircraftSpec,
    power_frac: f64,
    oat_c: f64,
    ias_kt: f64,
    density_sigma: f64,
) -> EngineThermalReadout {
    let lim = engine_thermal_limits_for(spec);
    if spec.family == AircraftFamily::Glider {
        return EngineThermalReadout {
            cht_c: oat_c,
            egt_or_itt_c: oat_c,
            oil_temp_c: oat_c,
            oil_press_psi: 0.0,
            health_band: EngineHealthBand::NormalGreenArc,
            notes: "Unpowered sailplane; no combustion heat sources.".into(),
        };
    }

    let p = power_frac.clamp(0.0, 1.15);
    let ram_cooling = if spec.family.is_rotorcraft() {
        1.0 // Blower / main rotor downwash cooling dominates at hover & cruise
    } else {
        (0.55 + (ias_kt / 110.0).min(0.85)) * density_sigma.clamp(0.35, 1.05).powf(0.25)
    };

    let cht_c = if lim.max_cht_c > 0.0 {
        (oat_c + 48.0 + (175.0 * p) / ram_cooling.max(0.5)).max(oat_c + 15.0)
    } else {
        0.0
    };
    let egt_or_itt_c = if spec.family == AircraftFamily::RegionalJet
        || spec.family == AircraftFamily::Turboprop
        || spec.family == AircraftFamily::UtilityRotorcraft
    {
        (380.0 + p * 440.0 + (oat_c - 15.0).max(0.0) * 2.2) / density_sigma.clamp(0.45, 1.0).powf(0.15)
    } else {
        440.0 + p * 395.0
    };
    let oil_temp_c = (oat_c + 42.0 + p * 54.0 / ram_cooling.max(0.65)).clamp(20.0, 165.0);
    let oil_press_psi = (lim.min_oil_press_psi + 12.0 + p * (lim.max_oil_press_psi - lim.min_oil_press_psi) * 0.65)
        .clamp(lim.min_oil_press_psi * 0.6, lim.max_oil_press_psi * 1.1);

    let over_itt = egt_or_itt_c > lim.max_egt_or_itt_c;
    let over_cht = lim.max_cht_c > 0.0 && cht_c > lim.max_cht_c;
    let over_oil = oil_temp_c > lim.max_oil_temp_c;
    let caution = (!over_itt && egt_or_itt_c > lim.max_egt_or_itt_c * 0.93)
        || (lim.max_cht_c > 0.0 && cht_c > lim.max_cht_c * 0.92)
        || oil_temp_c > lim.max_oil_temp_c * 0.92;

    let (health_band, notes) = if over_itt || over_cht || over_oil {
        (
            EngineHealthBand::RedlineExceeded,
            "Thermal redline exceeded: reduce power and increase cooling airspeed.".into(),
        )
    } else if caution {
        (
            EngineHealthBand::CautionYellowArc,
            "Temperatures in upper caution arc; monitor climb airspeed.".into(),
        )
    } else {
        (
            EngineHealthBand::NormalGreenArc,
            "All powerplant thermal and oil parameters within green arc.".into(),
        )
    };

    EngineThermalReadout {
        cht_c,
        egt_or_itt_c,
        oil_temp_c,
        oil_press_psi,
        health_band,
        notes,
    }
}
