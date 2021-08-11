//! Aircraft subsystems: fuel selector valve & imbalance torque, airframe/carb icing,
//! de-icing heat, brake thermal energy/fade, and cabin/hydraulic pressure state.

use crate::state::ControlInputs;
use serde::{Deserialize, Serialize};
use wd_aircraft::{AircraftSpec, EngineKind};
use wd_math::AtmosphereSample;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FuelSelector {
    Left,
    Right,
    #[default]
    Both,
    AuxTransfer,
    Off,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AircraftSystemsState {
    pub fuel_selector: FuelSelector,
    pub pitot_heat_on: bool,
    pub airframe_deice_on: bool,
    pub carb_heat_on: bool,
    /// Structural wing/tail ice accretion thickness fraction `[0, 1]`.
    pub airframe_ice_norm: f64,
    /// Carburetor / induction throat ice `[0, 1]` (affects PistonProp / PistonRotor).
    pub carb_ice_norm: f64,
    /// Pitot tube ice obstruction `[0, 1]` (when >= 0.65, IAS freezes at last value).
    pub pitot_ice_norm: f64,
    /// Left and right main-wheel brake disk temperatures (deg C, ambient 15 C .. fade 450 C).
    pub brake_temp_left_c: f64,
    pub brake_temp_right_c: f64,
    /// Hydraulic actuator system pressure (PSI, nominal ~3000 for jets/twin rotor, ~1500 turboprop).
    pub hydraulic_psi: f64,
    /// Cabin altitude (ft MSL) for pressurized turbine aircraft.
    pub cabin_altitude_ft: f64,
    /// Ambient frozen IAS held while pitot probe is iced over.
    pub iced_pitot_ias_kt: Option<f64>,
}

impl Default for AircraftSystemsState {
    fn default() -> Self {
        Self {
            fuel_selector: FuelSelector::Both,
            pitot_heat_on: true,
            airframe_deice_on: false,
            carb_heat_on: false,
            airframe_ice_norm: 0.0,
            carb_ice_norm: 0.0,
            pitot_ice_norm: 0.0,
            brake_temp_left_c: 15.0,
            brake_temp_right_c: 15.0,
            hydraulic_psi: 3000.0,
            cabin_altitude_ft: 0.0,
            iced_pitot_ias_kt: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SystemsEffects {
    /// Lift multiplier (<1.0 with structural icing).
    pub lift_factor: f64,
    /// Parasitic drag additive delta due to wing/airframe ice.
    pub ice_cd_delta: f64,
    /// Additional aircraft mass from ice accretion (kg).
    pub ice_mass_kg: f64,
    /// Net engine power/thrust multiplier (<1.0 when carb ice chokes piston intake).
    pub engine_power_factor: f64,
    /// Brake effectiveness `[0.25, 1.0]` scaled down as brake temperature exceeds 320 C.
    pub brake_eff_left: f64,
    pub brake_eff_right: f64,
    /// Roll moment caused by left vs right wing tank fuel imbalance (N*m, positive = right wing down).
    pub lateral_fuel_roll_nm: f64,
    pub pitot_frozen_ias_kt: Option<f64>,
    pub ice_annunciator: bool,
    pub fuel_imbalance_alert: bool,
}

impl AircraftSystemsState {
    /// Advances icing, brake heating/cooling, cabin pressurization, and hydraulics for `dt` seconds.
    pub fn step(
        &mut self,
        spec: &AircraftSpec,
        atm: &AtmosphereSample,
        inputs: &ControlInputs,
        fuel_left_kg: f64,
        fuel_right_kg: f64,
        tas_mps: f64,
        current_ias_kt: f64,
        in_visible_moisture: bool,
        on_ground: bool,
        dt: f64,
    ) -> SystemsEffects {
        let oat_c = atm.temp_k - 273.15;

        // 1. Structural & Pitot Icing in freezing visible moisture (-18 C .. +2 C)
        let in_icing_temp = (-18.0..=2.0).contains(&oat_c);
        if in_visible_moisture && in_icing_temp {
            let intensity = 0.012 * ((tas_mps / 45.0).clamp(0.4, 2.0));
            if self.airframe_deice_on {
                self.airframe_ice_norm = (self.airframe_ice_norm - 0.045 * dt).max(0.0);
            } else {
                self.airframe_ice_norm = (self.airframe_ice_norm + intensity * dt).min(1.0);
            }
            if self.pitot_heat_on {
                self.pitot_ice_norm = (self.pitot_ice_norm - 0.09 * dt).max(0.0);
            } else {
                self.pitot_ice_norm = (self.pitot_ice_norm + intensity * 1.8 * dt).min(1.0);
            }
        } else {
            let melt = if oat_c > 2.0 { 0.03 * (oat_c - 2.0).min(10.0) } else { 0.002 };
            let deice_bonus = if self.airframe_deice_on { 0.045 } else { 0.0 };
            self.airframe_ice_norm = (self.airframe_ice_norm - (melt + deice_bonus) * dt).max(0.0);
            let pitot_bonus = if self.pitot_heat_on { 0.08 } else { 0.0 };
            self.pitot_ice_norm = (self.pitot_ice_norm - (melt + pitot_bonus) * dt).max(0.0);
        }

        if self.pitot_ice_norm >= 0.65 {
            if self.iced_pitot_ias_kt.is_none() {
                self.iced_pitot_ias_kt = Some(current_ias_kt);
            }
        } else {
            self.iced_pitot_ias_kt = None;
        }

        // 2. Carburetor Icing (only piston engines in cool moist air + low throttle)
        if matches!(spec.propulsion.kind, EngineKind::PistonProp | EngineKind::PistonRotor) {
            let carb_risk = (-5.0..=22.0).contains(&oat_c) && inputs.throttle < 0.55;
            if self.carb_heat_on {
                self.carb_ice_norm = (self.carb_ice_norm - 0.08 * dt).max(0.0);
            } else if carb_risk {
                let rate = if in_visible_moisture { 0.015 } else { 0.0005 };
                self.carb_ice_norm = (self.carb_ice_norm + rate * dt).min(1.0);
            } else {
                self.carb_ice_norm = (self.carb_ice_norm - 0.01 * dt).max(0.0);
            }
        } else {
            self.carb_ice_norm = 0.0;
        }

        // 3. Wheel brake heating during ground deceleration & cooling in airflow
        let cooling_rate = 0.03 + (tas_mps / 60.0) * 0.08;
        let heat_gain_scale = if on_ground { tas_mps.min(80.0) * 0.45 } else { 0.0 };
        let ambient_c = oat_c.clamp(-25.0, 40.0);

        self.brake_temp_left_c +=
            (inputs.brake_left * heat_gain_scale - (self.brake_temp_left_c - ambient_c) * cooling_rate) * dt;
        self.brake_temp_right_c +=
            (inputs.brake_right * heat_gain_scale - (self.brake_temp_right_c - ambient_c) * cooling_rate) * dt;
        self.brake_temp_left_c = self.brake_temp_left_c.clamp(-30.0, 680.0);
        self.brake_temp_right_c = self.brake_temp_right_c.clamp(-30.0, 680.0);

        let brake_eff_left = brake_effectiveness(self.brake_temp_left_c);
        let brake_eff_right = brake_effectiveness(self.brake_temp_right_c);

        // 4. Pressurization & hydraulic pressure
        let target_hyd = if inputs.engine_running_cmd {
            if spec.propulsion.kind == EngineKind::Turbofan { 3000.0 } else { 1800.0 }
        } else if inputs.master_battery {
            1150.0
        } else {
            0.0
        };
        self.hydraulic_psi += (target_hyd - self.hydraulic_psi) * (dt * 1.8).min(1.0);
        let target_cabin_ft = if spec.propulsion.kind == EngineKind::Turbofan {
            (atm.pressure_alt_ft * 0.24).clamp(0.0, 8000.0)
        } else {
            atm.pressure_alt_ft
        };
        self.cabin_altitude_ft += (target_cabin_ft - self.cabin_altitude_ft) * (dt * 0.6).min(1.0);

        // 5. Fuel imbalance roll torque (right heavier => positive roll moment)
        let diff_kg = fuel_right_kg - fuel_left_kg;
        let arm_m = (spec.aero.wing_span_m * 0.22).clamp(0.35, 3.8);
        let lateral_fuel_roll_nm = diff_kg * 9.80665 * arm_m;
        let imbalance_limit = (spec.fuel.left_capacity_kg * 0.30).max(8.0);

        let carb_heat_penalty = if self.carb_heat_on { 0.93 } else { 1.0 };
        let engine_power_factor = (1.0 - self.carb_ice_norm * 0.42) * carb_heat_penalty;

        SystemsEffects {
            lift_factor: 1.0 - self.airframe_ice_norm * 0.22,
            ice_cd_delta: self.airframe_ice_norm * 0.028,
            ice_mass_kg: self.airframe_ice_norm * (spec.mass.empty_mass_kg * 0.025),
            engine_power_factor,
            brake_eff_left,
            brake_eff_right,
            lateral_fuel_roll_nm,
            pitot_frozen_ias_kt: self.iced_pitot_ias_kt,
            ice_annunciator: self.airframe_ice_norm > 0.15 || self.carb_ice_norm > 0.20,
            fuel_imbalance_alert: diff_kg.abs() > imbalance_limit,
        }
    }

    /// Consumes fuel according to the selected tank valve. Returns true if fuel flowed.
    pub fn draw_fuel(
        &self,
        burn_kg: f64,
        fuel_left_kg: &mut f64,
        fuel_right_kg: &mut f64,
        fuel_aux_kg: &mut f64,
    ) -> bool {
        if burn_kg <= 0.0 {
            return true;
        }
        match self.fuel_selector {
            FuelSelector::Off => false,
            FuelSelector::AuxTransfer => {
                if *fuel_aux_kg > 0.05 {
                    let take = burn_kg.min(*fuel_aux_kg);
                    *fuel_aux_kg -= take;
                    true
                } else {
                    draw_both(burn_kg, fuel_left_kg, fuel_right_kg)
                }
            }
            FuelSelector::Left => {
                if *fuel_left_kg > 0.01 {
                    *fuel_left_kg = (*fuel_left_kg - burn_kg).max(0.0);
                    true
                } else {
                    false
                }
            }
            FuelSelector::Right => {
                if *fuel_right_kg > 0.01 {
                    *fuel_right_kg = (*fuel_right_kg - burn_kg).max(0.0);
                    true
                } else {
                    false
                }
            }
            FuelSelector::Both => {
                if *fuel_aux_kg > 0.05 {
                    let take = burn_kg.min(*fuel_aux_kg);
                    *fuel_aux_kg -= take;
                    let rem = burn_kg - take;
                    if rem <= 1e-9 {
                        return true;
                    }
                    draw_both(rem, fuel_left_kg, fuel_right_kg)
                } else {
                    draw_both(burn_kg, fuel_left_kg, fuel_right_kg)
                }
            }
        }
    }

    pub fn has_usable_fuel(
        &self,
        fuel_left_kg: f64,
        fuel_right_kg: f64,
        fuel_aux_kg: f64,
    ) -> bool {
        match self.fuel_selector {
            FuelSelector::Off => false,
            FuelSelector::Left => fuel_left_kg > 0.05,
            FuelSelector::Right => fuel_right_kg > 0.05,
            FuelSelector::AuxTransfer | FuelSelector::Both => {
                (fuel_left_kg + fuel_right_kg + fuel_aux_kg) > 0.05
            }
        }
    }
}

fn draw_both(burn_kg: f64, left: &mut f64, right: &mut f64) -> bool {
    if *left + *right <= 0.01 {
        return false;
    }
    let half = 0.5 * burn_kg;
    if *left >= half && *right >= half {
        *left -= half;
        *right -= half;
    } else if *left > *right {
        let take_r = (*right).min(half);
        *right -= take_r;
        *left = (*left - (burn_kg - take_r)).max(0.0);
    } else {
        let take_l = (*left).min(half);
        *left -= take_l;
        *right = (*right - (burn_kg - take_l)).max(0.0);
    }
    true
}

fn brake_effectiveness(temp_c: f64) -> f64 {
    if temp_c <= 300.0 {
        1.0
    } else {
        (1.0 - ((temp_c - 300.0) / 360.0)).clamp(0.28, 1.0)
    }
}
