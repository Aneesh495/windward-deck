//! Fixed-timestep 120 Hz RK4 rigid-body integrator, time acceleration, and state snapshots.

use crate::failures::FailureState;
use crate::fixed_wing::evaluate_fixed_wing;
use crate::ground::evaluate_ground_contact;
use crate::hazards::WeatherHazardField;
use crate::rotorcraft::evaluate_rotorcraft;
use crate::state::*;
use crate::systems::{AircraftSystemsState, SystemsEffects};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use wd_aircraft::AircraftSpec;
use wd_math::{
    wrap_360, AtmosphereState, DMat3, DQuat, DVec3, DrydenTurbulence, EulerAngles, WindField,
    GRAVITY_MPS2, MPS_TO_KT, M_TO_FT, RAD_TO_DEG,
};

/// Fixed simulation tick period (120 Hz).
pub const FIXED_SIM_DT: f64 = 1.0 / 120.0;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimSnapshot {
    pub schema_version: u32,
    pub aircraft_id: String,
    pub aircraft_spec_sha256: String,
    pub profile: SimProfile,
    pub state: RigidBodyState,
    pub atmosphere: AtmosphereState,
    pub wind: WindField,
    pub turbulence: DrydenTurbulence,
    pub state_sha256: String,
}

impl SimSnapshot {
    pub fn compute_hash(state: &RigidBodyState, aircraft_id: &str) -> String {
        let val = serde_json::to_value(&(aircraft_id, state)).unwrap_or_default();
        let canon = canonicalize_json_num(&val);
        let bytes = serde_json::to_vec(&canon).unwrap_or_default();
        let d = Sha256::digest(&bytes);
        d.iter().map(|b| format!("{:02x}", b)).collect()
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

struct Derivative {
    d_pos: DVec3,
    d_vel: DVec3,
    d_quat: DQuat,
    d_omega: DVec3,
    rotor_rpm_dot: f64,
    fuel_flow_kgps: f64,
    prop_rpm_target: f64,
    tas_mps: f64,
    eas_mps: f64,
    mach: f64,
    alpha_deg: f64,
    beta_deg: f64,
    load_factor_g: f64,
    stall_warning: bool,
    vrs_warning: bool,
    overspeed_warning: bool,
    low_rotor_rpm_warning: bool,
    any_on_ground: bool,
    on_prepared_surface: bool,
    gear_contacts: Vec<GearContactTelemetry>,
    crash: CrashReason,
}

#[derive(Debug, Clone)]
pub struct FlightSimulator {
    pub spec: AircraftSpec,
    pub profile: SimProfile,
    pub state: RigidBodyState,
    pub atmosphere: AtmosphereState,
    pub wind: WindField,
    pub turbulence: DrydenTurbulence,
    pub time_accel: TimeAccel,
    pub failures: FailureState,
    pub systems: AircraftSystemsState,
    pub hazards: WeatherHazardField,
    pub last_systems_effects: Option<SystemsEffects>,
    pub last_telemetry: SimTelemetry,
    inv_inertia: DMat3,
    inertia: DMat3,
}

impl FlightSimulator {
    pub fn new(
        spec: AircraftSpec,
        profile: SimProfile,
        atmosphere: AtmosphereState,
        wind: WindField,
        seed: u64,
    ) -> Result<Self, SimError> {
        spec.validate()?;
        let inertia = spec.mass.inertia_matrix();
        let inv_inertia = inertia.try_inverse().map_err(|_| {
            SimError::InvalidInput("inertia matrix is singular".into())
        })?;

        let fuel_frac = spec.fuel.default_fraction.clamp(0.0, 1.0);
        let init_rotor_rpm = spec.rotor.as_ref().map(|r| r.nominal_rpm).unwrap_or(0.0);

        let state = RigidBodyState {
            pos_ned_m: DVec3::ZERO,
            vel_ned_mps: DVec3::ZERO,
            attitude: DQuat::IDENTITY,
            omega_body_rps: DVec3::ZERO,
            fuel_left_kg: spec.fuel.left_capacity_kg * fuel_frac,
            fuel_right_kg: spec.fuel.right_capacity_kg * fuel_frac,
            fuel_aux_kg: spec.fuel.aux_capacity_kg * fuel_frac,
            payload_kg: spec.mass.default_payload_kg,
            battery_charge_ah: spec.electrical.battery_capacity_ah,
            bus_volts: spec.electrical.bus_nominal_volts,
            engine_spool: 0.15,
            prop_rpm: 750.0,
            prop_azimuth_rad: 0.0,
            rotor_rpm: init_rotor_rpm,
            rotor_azimuth_rad: 0.0,
            flaps_actual: 0.0,
            gear_actual: 1.0,
            spoilers_actual: 0.0,
            sim_time_s: 0.0,
            tick_count: 0,
            airborne_time_s: 0.0,
            on_ground: true,
            crash: CrashReason::None,
        };

        let mut sim = Self {
            spec,
            profile,
            state,
            atmosphere,
            wind,
            turbulence: DrydenTurbulence::new(seed),
            time_accel: TimeAccel::X1,
            failures: FailureState::default(),
            systems: AircraftSystemsState::default(),
            hazards: WeatherHazardField::default(),
            last_systems_effects: None,
            last_telemetry: SimTelemetry {
                sim_time_s: 0.0,
                tick_count: 0,
                altitude_msl_ft: 0.0,
                altitude_agl_ft: 0.0,
                ground_speed_kt: 0.0,
                tas_kt: 0.0,
                ias_kt: 0.0,
                mach: 0.0,
                vsi_fpm: 0.0,
                alpha_deg: 0.0,
                beta_deg: 0.0,
                roll_deg: 0.0,
                pitch_deg: 0.0,
                heading_true_deg: 0.0,
                load_factor_g: 1.0,
                engine_power_pct: 0.0,
                fuel_flow_kgph: 0.0,
                fuel_remaining_kg: 0.0,
                rotor_rpm_pct: 0.0,
                stall_warning: false,
                vrs_warning: false,
                overspeed_warning: false,
                low_rotor_rpm_warning: false,
                on_ground: true,
                on_prepared_surface: true,
                gear_contacts: Vec::new(),
                total_mechanical_energy_j: 0.0,
                crash: CrashReason::None,
            },
            inv_inertia,
            inertia,
        };
        sim.last_telemetry = sim.compute_telemetry(&FlatTerrain { elevation_m: 0.0 }, &ControlInputs::default());
        Ok(sim)
    }

    /// Places the aircraft cleanly on ground at `(north, east)` with heading `heading_deg`, resting on gear/skids.
    pub fn place_on_ground(
        &mut self,
        north_m: f64,
        east_m: f64,
        heading_deg: f64,
        terrain: &dyn TerrainSurfaceQuery,
        engine_idle: bool,
    ) {
        let sample = terrain.sample_ned(north_m, east_m);
        let max_gear_z = self
            .spec
            .gear
            .points
            .iter()
            .map(|p| p.pos_body_m.z)
            .fold(1.0_f64, f64::max);
        let static_deflection = 0.04;
        let cg_alt_m = sample.elevation_m + max_gear_z - static_deflection;

        self.state.pos_ned_m = DVec3::new(north_m, east_m, -cg_alt_m);
        self.state.vel_ned_mps = DVec3::ZERO;
        self.state.attitude = DQuat::from_euler(EulerAngles::from_deg(0.0, 0.0, heading_deg));
        self.state.omega_body_rps = DVec3::ZERO;
        self.state.gear_actual = 1.0;
        self.state.on_ground = true;
        self.state.crash = CrashReason::None;
        self.state.engine_spool = if engine_idle { 0.18 } else { 0.0 };
        self.state.rotor_rpm = if engine_idle {
            self.spec.rotor.as_ref().map(|r| r.nominal_rpm).unwrap_or(0.0)
        } else {
            0.0
        };
        self.last_telemetry = self.compute_telemetry(terrain, &ControlInputs::default());
    }

    /// Places the aircraft in trimmed airborne flight at `(north, east, alt_msl_m)` with forward airspeed `tas_mps`.
    pub fn place_in_flight(
        &mut self,
        north_m: f64,
        east_m: f64,
        alt_msl_m: f64,
        heading_deg: f64,
        pitch_deg: f64,
        roll_deg: f64,
        tas_mps: f64,
        gear_down: bool,
    ) {
        let q = DQuat::from_euler(EulerAngles::from_deg(roll_deg, pitch_deg, heading_deg));
        self.state.pos_ned_m = DVec3::new(north_m, east_m, -alt_msl_m);
        self.state.attitude = q;
        self.state.vel_ned_mps = q.rotate_body_to_world(DVec3::new(tas_mps, 0.0, 0.0));
        self.state.omega_body_rps = DVec3::ZERO;
        self.state.gear_actual = if gear_down { 1.0 } else { 0.0 };
        self.state.on_ground = false;
        self.state.crash = CrashReason::None;
        self.state.engine_spool = 0.65;
        self.state.rotor_rpm = self.spec.rotor.as_ref().map(|r| r.nominal_rpm).unwrap_or(0.0);
    }

    pub fn snapshot(&self) -> SimSnapshot {
        SimSnapshot {
            schema_version: 1,
            aircraft_id: self.spec.id.clone(),
            aircraft_spec_sha256: self.spec.provenance.spec_sha256.clone(),
            profile: self.profile,
            state: self.state.clone(),
            atmosphere: self.atmosphere,
            wind: self.wind.clone(),
            turbulence: self.turbulence.clone(),
            state_sha256: SimSnapshot::compute_hash(&self.state, &self.spec.id),
        }
    }

    pub fn restore_snapshot(&mut self, snap: &SimSnapshot) -> Result<(), SimError> {
        if snap.aircraft_id != self.spec.id {
            return Err(SimError::SnapshotMismatch(format!(
                "snapshot aircraft '{}' != simulator '{}'",
                snap.aircraft_id, self.spec.id
            )));
        }
        let expected = SimSnapshot::compute_hash(&snap.state, &snap.aircraft_id);
        if expected != snap.state_sha256 {
            return Err(SimError::SnapshotMismatch(
                "snapshot state_sha256 failed integrity verification".into(),
            ));
        }
        self.profile = snap.profile;
        self.state = snap.state.clone();
        self.atmosphere = snap.atmosphere;
        self.wind = snap.wind.clone();
        self.turbulence = snap.turbulence.clone();
        Ok(())
    }

    /// Advances simulation by `time_accel` integer fixed `1/120 s` ticks.
    pub fn step_accelerated(
        &mut self,
        raw_inputs: &ControlInputs,
        terrain: &dyn TerrainSurfaceQuery,
    ) -> Result<&SimTelemetry, SimError> {
        let count = self.time_accel.substeps_per_frame_tick();
        for _ in 0..count {
            self.step_fixed(raw_inputs, terrain)?;
        }
        Ok(&self.last_telemetry)
    }

    /// Executes exactly one deterministic 120 Hz (`dt = 1/120 s`) RK4 simulation tick.
    pub fn step_fixed(
        &mut self,
        raw_inputs: &ControlInputs,
        terrain: &dyn TerrainSurfaceQuery,
    ) -> Result<&SimTelemetry, SimError> {
        let mut inputs = (*raw_inputs).sanitized()?;
        self.failures.apply_to_inputs(&mut inputs);
        let dt = FIXED_SIM_DT;

        // Advance actuators (flaps, gear, spoilers, engine spool)
        let flap_rate = 0.25 * dt;
        self.state.flaps_actual += (inputs.flaps - self.state.flaps_actual).clamp(-flap_rate, flap_rate);

        let gear_target = if self.spec.aero.has_retractable_gear {
            if inputs.gear_down { 1.0 } else { 0.0 }
        } else {
            1.0
        };
        let gear_rate = 0.22 * dt;
        self.state.gear_actual += (gear_target - self.state.gear_actual).clamp(-gear_rate, gear_rate);

        let spoiler_rate = 0.8 * dt;
        self.state.spoilers_actual += (inputs.spoilers - self.state.spoilers_actual).clamp(-spoiler_rate, spoiler_rate);

        let has_fuel = self.systems.has_usable_fuel(
            self.state.fuel_left_kg,
            self.state.fuel_right_kg,
            self.state.fuel_aux_kg,
        ) || self.spec.propulsion.kind == wd_aircraft::EngineKind::UnpoweredGlider;
        let atm_now = self.atmosphere.sample(-self.state.pos_ned_m.z);
        let prev_tas_mps = self.last_telemetry.tas_kt / MPS_TO_KT;
        let sys_fx = self.systems.step(
            &self.spec,
            &atm_now,
            &inputs,
            self.state.fuel_left_kg,
            self.state.fuel_right_kg,
            prev_tas_mps,
            self.last_telemetry.ias_kt,
            self.hazards.visible_moisture,
            self.state.on_ground,
            dt,
        );
        let eff_throttle_target = if inputs.engine_running_cmd && inputs.mixture > 0.1 && has_fuel {
            inputs.throttle.max(0.12) * sys_fx.engine_power_factor
        } else {
            0.0
        };
        let alpha_spool = (dt / self.spec.propulsion.spool_tau_s.max(0.05)).clamp(0.0, 1.0);
        self.state.engine_spool += (eff_throttle_target - self.state.engine_spool) * alpha_spool;

        // Sample turbulence & weather hazards (microburst/wake) once per fixed tick
        let center_sample = terrain.sample_ned(self.state.pos_ned_m.x, self.state.pos_ned_m.y);
        let agl_m = (-self.state.pos_ned_m.z - center_sample.elevation_m).max(0.0);
        let (turb_v_ned, turb_omega) = self.turbulence.step(
            dt,
            self.state.vel_ned_mps.length(),
            agl_m,
            self.wind.turbulence_intensity,
        );
        let (haz_v_ned, haz_omega) =
            self.hazards
                .sample_wind_delta(self.state.pos_ned_m, agl_m, self.spec.aero.wing_span_m);
        let wind_ned =
            self.wind
                .sample_ned(self.state.pos_ned_m, agl_m, self.state.sim_time_s)
                + turb_v_ned
                + haz_v_ned;
        let total_turb_omega = turb_omega + haz_omega;

        // RK4 integration over (pos, vel, attitude, omega)
        let s0 = self.state.clone();
        let k1 = self.eval_derivative_with_sys(&s0, &inputs, terrain, wind_ned, total_turb_omega, &sys_fx);

        let s1 = advance_state_euler(&s0, &k1, 0.5 * dt);
        let k2 = self.eval_derivative_with_sys(&s1, &inputs, terrain, wind_ned, total_turb_omega, &sys_fx);

        let s2 = advance_state_euler(&s0, &k2, 0.5 * dt);
        let k3 = self.eval_derivative_with_sys(&s2, &inputs, terrain, wind_ned, total_turb_omega, &sys_fx);

        let s3 = advance_state_euler(&s0, &k3, dt);
        let k4 = self.eval_derivative_with_sys(&s3, &inputs, terrain, wind_ned, total_turb_omega, &sys_fx);

        self.state.pos_ned_m += (k1.d_pos + 2.0 * k2.d_pos + 2.0 * k3.d_pos + k4.d_pos) * (dt / 6.0);
        self.state.vel_ned_mps += (k1.d_vel + 2.0 * k2.d_vel + 2.0 * k3.d_vel + k4.d_vel) * (dt / 6.0);

        let q_step = DQuat::new(
            self.state.attitude.w
                + (k1.d_quat.w + 2.0 * k2.d_quat.w + 2.0 * k3.d_quat.w + k4.d_quat.w) * (dt / 6.0),
            self.state.attitude.x
                + (k1.d_quat.x + 2.0 * k2.d_quat.x + 2.0 * k3.d_quat.x + k4.d_quat.x) * (dt / 6.0),
            self.state.attitude.y
                + (k1.d_quat.y + 2.0 * k2.d_quat.y + 2.0 * k3.d_quat.y + k4.d_quat.y) * (dt / 6.0),
            self.state.attitude.z
                + (k1.d_quat.z + 2.0 * k2.d_quat.z + 2.0 * k3.d_quat.z + k4.d_quat.z) * (dt / 6.0),
        )
        .normalized();
        self.state.attitude = q_step;
        self.state.omega_body_rps +=
            (k1.d_omega + 2.0 * k2.d_omega + 2.0 * k3.d_omega + k4.d_omega) * (dt / 6.0);

        // Ensure finite simulation state
        self.state.pos_ned_m.ensure_finite("pos_ned_m").map_err(|_| SimError::NonFiniteState { context: "pos_ned_m" })?;
        self.state.vel_ned_mps.ensure_finite("vel_ned_mps").map_err(|_| SimError::NonFiniteState { context: "vel_ned_mps" })?;

        // Update rotor / prop RPM & azimuth
        if self.spec.family.is_rotorcraft() {
            let rpm_dot = (k1.rotor_rpm_dot + 2.0 * k2.rotor_rpm_dot + 2.0 * k3.rotor_rpm_dot + k4.rotor_rpm_dot) / 6.0;
            self.state.rotor_rpm = (self.state.rotor_rpm + rpm_dot * dt).clamp(0.0, 650.0);
            self.state.rotor_azimuth_rad =
                (self.state.rotor_azimuth_rad + (self.state.rotor_rpm * 2.0 * std::f64::consts::PI / 60.0) * dt)
                    .rem_euclid(std::f64::consts::TAU);
        } else {
            self.state.prop_rpm += (k1.prop_rpm_target - self.state.prop_rpm) * (dt * 4.0).min(1.0);
            self.state.prop_azimuth_rad =
                (self.state.prop_azimuth_rad + (self.state.prop_rpm * 2.0 * std::f64::consts::PI / 60.0) * dt)
                    .rem_euclid(std::f64::consts::TAU);
        }

        // Fuel consumption split across active tanks plus any active leak
        let burn_kg = (k1.fuel_flow_kgps + self.failures.fuel_leak_kgps.max(0.0)) * dt;
        if burn_kg > 0.0 {
            self.consume_fuel(burn_kg);
        }

        // Electrical bus update
        self.update_electrical(&inputs, dt);

        self.state.sim_time_s += dt;
        self.state.tick_count += 1;
        self.state.on_ground = k1.any_on_ground;
        if !self.state.on_ground {
            self.state.airborne_time_s += dt;
        }

        // Structural load-factor crash check
        if k1.load_factor_g > self.spec.limits.max_g_pos * 1.45
            || k1.load_factor_g < self.spec.limits.max_g_neg * 1.65
        {
            self.state.crash = CrashReason::StructuralOverG;
        } else if k1.crash != CrashReason::None {
            self.state.crash = k1.crash;
        }

        // Re-evaluate final telemetry
        let total_mass = self
            .spec
            .mass
            .total_mass_kg(self.state.total_fuel_kg(), self.state.payload_kg);
        let alt_msl_m = -self.state.pos_ned_m.z;
        let final_terrain = terrain.sample_ned(self.state.pos_ned_m.x, self.state.pos_ned_m.y);
        let agl_final = (alt_msl_m - final_terrain.elevation_m).max(0.0);
        let ke = 0.5 * total_mass * self.state.vel_ned_mps.length_sq();
        let pe = total_mass * GRAVITY_MPS2 * alt_msl_m;
        let euler = self.state.attitude.to_euler();
        let gs_mps = self.state.vel_ned_mps.x.hypot(self.state.vel_ned_mps.y);

        let indicated_ias_kt = if self.failures.pitot_blocked {
            self.failures.frozen_ias_kt.unwrap_or(0.0)
        } else if let Some(frozen) = sys_fx.pitot_frozen_ias_kt {
            frozen
        } else {
            k1.eas_mps * MPS_TO_KT
        };
        self.last_systems_effects = Some(sys_fx);

        self.last_telemetry = SimTelemetry {
            sim_time_s: self.state.sim_time_s,
            tick_count: self.state.tick_count,
            altitude_msl_ft: alt_msl_m * M_TO_FT,
            altitude_agl_ft: agl_final * M_TO_FT,
            ground_speed_kt: gs_mps * MPS_TO_KT,
            tas_kt: k1.tas_mps * MPS_TO_KT,
            ias_kt: indicated_ias_kt,
            mach: k1.mach,
            vsi_fpm: (-self.state.vel_ned_mps.z) * M_TO_FT * 60.0,
            alpha_deg: k1.alpha_deg,
            beta_deg: k1.beta_deg,
            roll_deg: euler.roll * RAD_TO_DEG,
            pitch_deg: euler.pitch * RAD_TO_DEG,
            heading_true_deg: wrap_360(euler.yaw * RAD_TO_DEG),
            load_factor_g: k1.load_factor_g,
            engine_power_pct: self.state.engine_spool * 100.0,
            fuel_flow_kgph: k1.fuel_flow_kgps * 3600.0,
            fuel_remaining_kg: self.state.total_fuel_kg(),
            rotor_rpm_pct: self
                .spec
                .rotor
                .as_ref()
                .map(|r| (self.state.rotor_rpm / r.nominal_rpm) * 100.0)
                .unwrap_or(0.0),
            stall_warning: k1.stall_warning,
            vrs_warning: k1.vrs_warning,
            overspeed_warning: k1.overspeed_warning,
            low_rotor_rpm_warning: k1.low_rotor_rpm_warning,
            on_ground: k1.any_on_ground,
            on_prepared_surface: k1.on_prepared_surface,
            gear_contacts: k1.gear_contacts,
            total_mechanical_energy_j: ke + pe,
            crash: self.state.crash,
        };

        Ok(&self.last_telemetry)
    }

    pub fn compute_telemetry(&self, terrain: &dyn TerrainSurfaceQuery, inputs: &ControlInputs) -> SimTelemetry {
        let deriv = self.eval_derivative(&self.state, inputs, terrain, DVec3::ZERO, DVec3::ZERO);
        let total_mass = self
            .spec
            .mass
            .total_mass_kg(self.state.total_fuel_kg(), self.state.payload_kg);
        let alt_msl_m = -self.state.pos_ned_m.z;
        let sample = terrain.sample_ned(self.state.pos_ned_m.x, self.state.pos_ned_m.y);
        let agl = (alt_msl_m - sample.elevation_m).max(0.0);
        let euler = self.state.attitude.to_euler();
        let ke = 0.5 * total_mass * self.state.vel_ned_mps.length_sq();
        let pe = total_mass * GRAVITY_MPS2 * alt_msl_m;
        SimTelemetry {
            sim_time_s: self.state.sim_time_s,
            tick_count: self.state.tick_count,
            altitude_msl_ft: alt_msl_m * M_TO_FT,
            altitude_agl_ft: agl * M_TO_FT,
            ground_speed_kt: self.state.vel_ned_mps.x.hypot(self.state.vel_ned_mps.y) * MPS_TO_KT,
            tas_kt: deriv.tas_mps * MPS_TO_KT,
            ias_kt: deriv.eas_mps * MPS_TO_KT,
            mach: deriv.mach,
            vsi_fpm: (-self.state.vel_ned_mps.z) * M_TO_FT * 60.0,
            alpha_deg: deriv.alpha_deg,
            beta_deg: deriv.beta_deg,
            roll_deg: euler.roll * RAD_TO_DEG,
            pitch_deg: euler.pitch * RAD_TO_DEG,
            heading_true_deg: wrap_360(euler.yaw * RAD_TO_DEG),
            load_factor_g: deriv.load_factor_g,
            engine_power_pct: self.state.engine_spool * 100.0,
            fuel_flow_kgph: deriv.fuel_flow_kgps * 3600.0,
            fuel_remaining_kg: self.state.total_fuel_kg(),
            rotor_rpm_pct: self
                .spec
                .rotor
                .as_ref()
                .map(|r| (self.state.rotor_rpm / r.nominal_rpm) * 100.0)
                .unwrap_or(0.0),
            stall_warning: deriv.stall_warning,
            vrs_warning: deriv.vrs_warning,
            overspeed_warning: deriv.overspeed_warning,
            low_rotor_rpm_warning: deriv.low_rotor_rpm_warning,
            on_ground: deriv.any_on_ground,
            on_prepared_surface: deriv.on_prepared_surface,
            gear_contacts: deriv.gear_contacts,
            total_mechanical_energy_j: ke + pe,
            crash: self.state.crash,
        }
    }

    fn eval_derivative(
        &self,
        state: &RigidBodyState,
        inputs: &ControlInputs,
        terrain: &dyn TerrainSurfaceQuery,
        wind_ned: DVec3,
        turb_omega_body: DVec3,
    ) -> Derivative {
        let neut = SystemsEffects {
            lift_factor: 1.0,
            ice_cd_delta: 0.0,
            ice_mass_kg: 0.0,
            engine_power_factor: 1.0,
            brake_eff_left: 1.0,
            brake_eff_right: 1.0,
            lateral_fuel_roll_nm: 0.0,
            pitot_frozen_ias_kt: None,
            ice_annunciator: false,
            fuel_imbalance_alert: false,
        };
        self.eval_derivative_with_sys(state, inputs, terrain, wind_ned, turb_omega_body, &neut)
    }

    fn eval_derivative_with_sys(
        &self,
        state: &RigidBodyState,
        inputs: &ControlInputs,
        terrain: &dyn TerrainSurfaceQuery,
        wind_ned: DVec3,
        turb_omega_body: DVec3,
        sys: &SystemsEffects,
    ) -> Derivative {
        let total_mass = self
            .spec
            .mass
            .total_mass_kg(state.total_fuel_kg(), state.payload_kg)
            + sys.ice_mass_kg;
        let alt_msl_m = -state.pos_ned_m.z;
        let atm = self.atmosphere.sample(alt_msl_m);
        let terrain_sample = terrain.sample_ned(state.pos_ned_m.x, state.pos_ned_m.y);
        let agl_m = (alt_msl_m - terrain_sample.elevation_m).max(0.0);

        let eff_profile = if self.failures.sas_failed && self.profile == SimProfile::Assisted {
            SimProfile::Advanced
        } else {
            self.profile
        };

        let (
            force_body_aero_prop,
            moment_body_aero_prop,
            rotor_rpm_dot,
            fuel_flow_kgps,
            prop_rpm_target,
            tas_mps,
            eas_mps,
            mach,
            alpha_deg,
            beta_deg,
            stall_warning,
            vrs_warning,
            overspeed_warning,
            low_rotor_rpm_warning,
        ) = if self.spec.family.is_rotorcraft() {
            let rf = evaluate_rotorcraft(
                &self.spec,
                state,
                inputs,
                eff_profile,
                &atm,
                wind_ned,
                turb_omega_body,
                agl_m,
            );
            (
                rf.force_body_n,
                rf.moment_body_nm,
                rf.rotor_rpm_dot,
                rf.fuel_flow_kgps,
                0.0,
                rf.tas_mps,
                rf.eas_mps,
                atm.mach(rf.tas_mps),
                rf.alpha_deg,
                rf.beta_deg,
                false,
                rf.vrs_warning,
                rf.overspeed_warning,
                rf.low_rotor_rpm_warning,
            )
        } else {
            let fw = evaluate_fixed_wing(
                &self.spec,
                state,
                inputs,
                eff_profile,
                &atm,
                wind_ned,
                turb_omega_body,
                agl_m,
            );
            (
                fw.force_body_n,
                fw.moment_body_nm,
                0.0,
                fw.fuel_flow_kgps,
                fw.prop_rpm_target,
                fw.tas_mps,
                fw.eas_mps,
                fw.mach,
                fw.alpha_deg,
                fw.beta_deg,
                fw.stall_warning,
                false,
                fw.overspeed_warning,
                false,
            )
        };

        let steering_cmd = inputs.rudder;
        let ground = evaluate_ground_contact(
            &self.spec,
            state,
            terrain,
            steering_cmd,
            inputs.brake_left * sys.brake_eff_left,
            inputs.brake_right * sys.brake_eff_right,
            inputs.parking_brake,
            total_mass,
        );

        let ice_drag_extra_n = if !self.spec.family.is_rotorcraft() && sys.ice_cd_delta > 0.0 {
            0.5 * atm.density_kgm3 * tas_mps * tas_mps * self.spec.aero.wing_area_m2 * sys.ice_cd_delta
        } else {
            0.0
        };
        let mut adj_force_body = force_body_aero_prop;
        adj_force_body.x -= ice_drag_extra_n;
        adj_force_body.z *= sys.lift_factor;

        let force_aero_ned = state.attitude.rotate_body_to_world(adj_force_body);
        let gravity_ned = DVec3::new(0.0, 0.0, total_mass * GRAVITY_MPS2);
        let total_force_ned = force_aero_ned + gravity_ned + ground.force_ned_n;

        // Body aerodynamic load factor n_z = -F_aero_z / weight (gear shocks are checked via max_touchdown_sink_mps)
        let load_factor_g = -adj_force_body.z / (total_mass * GRAVITY_MPS2);

        let total_moment_body =
            moment_body_aero_prop + ground.moment_body_nm + DVec3::new(sys.lateral_fuel_roll_nm, 0.0, 0.0);
        let i_omega = self.inertia.mul_vec(state.omega_body_rps);
        let gyro_term = state.omega_body_rps.cross(i_omega);
        let d_omega = self.inv_inertia.mul_vec(total_moment_body - gyro_term);

        Derivative {
            d_pos: state.vel_ned_mps,
            d_vel: total_force_ned / total_mass,
            d_quat: state.attitude.derivative(state.omega_body_rps),
            d_omega,
            rotor_rpm_dot,
            fuel_flow_kgps,
            prop_rpm_target,
            tas_mps,
            eas_mps,
            mach,
            alpha_deg,
            beta_deg,
            load_factor_g,
            stall_warning,
            vrs_warning,
            overspeed_warning,
            low_rotor_rpm_warning,
            any_on_ground: ground.any_on_ground,
            on_prepared_surface: ground.on_prepared_surface,
            gear_contacts: ground.gear_contacts,
            crash: ground.crash,
        }
    }

    fn consume_fuel(&mut self, burn_kg: f64) {
        let _ = self.systems.draw_fuel(
            burn_kg,
            &mut self.state.fuel_left_kg,
            &mut self.state.fuel_right_kg,
            &mut self.state.fuel_aux_kg,
        );
    }

    fn update_electrical(&mut self, inputs: &ControlInputs, dt: f64) {
        if !inputs.master_battery {
            self.state.bus_volts = 0.0;
            return;
        }
        let mut load_amps = 1.5;
        if inputs.avionics_master {
            load_amps += self.spec.electrical.avionics_load_amps;
        }
        if inputs.lights_master {
            load_amps += self.spec.electrical.lights_load_amps;
        }
        let gen_amps = if !self.failures.alternator_failed && self.state.engine_spool > 0.10 {
            self.spec.electrical.alternator_max_amps.min(load_amps + 12.0)
        } else {
            0.0
        };
        let net_amps = gen_amps - load_amps;
        self.state.battery_charge_ah = (self.state.battery_charge_ah + net_amps * (dt / 3600.0))
            .clamp(0.0, self.spec.electrical.battery_capacity_ah);
        if self.state.battery_charge_ah <= 0.01 && gen_amps <= 0.0 {
            self.state.bus_volts = 0.0;
        } else if gen_amps > load_amps {
            self.state.bus_volts = self.spec.electrical.bus_nominal_volts;
        } else {
            self.state.bus_volts = self.spec.electrical.bus_nominal_volts * 0.88;
        }
    }
}

fn advance_state_euler(s: &RigidBodyState, d: &Derivative, dt: f64) -> RigidBodyState {
    let mut next = s.clone();
    next.pos_ned_m += d.d_pos * dt;
    next.vel_ned_mps += d.d_vel * dt;
    next.attitude = DQuat::new(
        s.attitude.w + d.d_quat.w * dt,
        s.attitude.x + d.d_quat.x * dt,
        s.attitude.y + d.d_quat.y * dt,
        s.attitude.z + d.d_quat.z * dt,
    )
    .normalized();
    next.omega_body_rps += d.d_omega * dt;
    next
}
