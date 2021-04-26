//! Simulation state, control inputs, terrain query contract, and error types.

use serde::{Deserialize, Serialize};
use thiserror::Error;
use wd_aircraft::AircraftError;
use wd_math::{DQuat, DVec3, M_TO_FT, MPS_TO_KT};

#[derive(Debug, Error, Clone, PartialEq)]
pub enum SimError {
    #[error("non-finite simulation value in {context}")]
    NonFiniteState { context: &'static str },
    #[error("invalid configuration or step parameter: {0}")]
    InvalidInput(String),
    #[error("aircraft spec error: {0}")]
    Aircraft(#[from] AircraftError),
    #[error("snapshot mismatch: {0}")]
    SnapshotMismatch(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SimProfile {
    #[default]
    Assisted,
    Advanced,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TimeAccel {
    #[default]
    X1 = 1,
    X2 = 2,
    X4 = 4,
}

impl TimeAccel {
    pub fn substeps_per_frame_tick(self) -> u32 {
        match self {
            Self::X1 => 1,
            Self::X2 => 2,
            Self::X4 => 4,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CrashReason {
    #[default]
    None,
    HardLanding,
    TailOrWingStrike,
    GearUpGroundImpact,
    StructuralOverG,
    TerrainCollision,
}

impl CrashReason {
    pub fn is_crashed(self) -> bool {
        self != Self::None
    }
}

/// Pilot control inputs fed into the 120 Hz rigid-body simulation loop.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ControlInputs {
    /// Roll command `[-1, 1]` (positive = right wing down / right cyclic).
    pub aileron: f64,
    /// Pitch command `[-1, 1]` (positive = nose up / aft cyclic).
    pub elevator: f64,
    /// Yaw/pedal command `[-1, 1]` (positive = yaw right).
    pub rudder: f64,
    /// Engine throttle `[0, 1]` (or negative `[-0.3, 0]` for ground beta/reverse).
    pub throttle: f64,
    /// Helicopter collective pitch `[0, 1]`.
    pub collective: f64,
    /// Propeller RPM lever `[0, 1]`.
    pub prop_lever: f64,
    /// Mixture / fuel condition `[0, 1]`.
    pub mixture: f64,
    /// Flap target normalized `[0, 1]`.
    pub flaps: f64,
    /// Airbrake / spoiler command `[0, 1]`.
    pub spoilers: f64,
    /// Landing gear handle (`true` = down).
    pub gear_down: bool,
    /// Left & right differential toe brakes `[0, 1]`.
    pub brake_left: f64,
    pub brake_right: f64,
    pub parking_brake: bool,
    /// Pitch trim `[-1, 1]`.
    pub trim_pitch: f64,
    pub trim_roll: f64,
    pub trim_yaw: f64,
    /// Systems & switches.
    pub master_battery: bool,
    pub avionics_master: bool,
    pub lights_master: bool,
    pub engine_running_cmd: bool,
    pub rotor_governor: bool,
    /// Glider aerotow / winch launch active command.
    pub tow_connected: bool,
}

impl Default for ControlInputs {
    fn default() -> Self {
        Self {
            aileron: 0.0,
            elevator: 0.0,
            rudder: 0.0,
            throttle: 0.0,
            collective: 0.0,
            prop_lever: 1.0,
            mixture: 1.0,
            flaps: 0.0,
            spoilers: 0.0,
            gear_down: true,
            brake_left: 0.0,
            brake_right: 0.0,
            parking_brake: false,
            trim_pitch: 0.0,
            trim_roll: 0.0,
            trim_yaw: 0.0,
            master_battery: true,
            avionics_master: true,
            lights_master: true,
            engine_running_cmd: true,
            rotor_governor: true,
            tow_connected: false,
        }
    }
}

impl ControlInputs {
    pub fn sanitized(mut self) -> Result<Self, SimError> {
        let fields = [
            self.aileron,
            self.elevator,
            self.rudder,
            self.throttle,
            self.collective,
            self.prop_lever,
            self.mixture,
            self.flaps,
            self.spoilers,
            self.brake_left,
            self.brake_right,
            self.trim_pitch,
            self.trim_roll,
            self.trim_yaw,
        ];
        if fields.iter().any(|v| !v.is_finite()) {
            return Err(SimError::NonFiniteState {
                context: "ControlInputs::sanitized",
            });
        }
        self.aileron = self.aileron.clamp(-1.0, 1.0);
        self.elevator = self.elevator.clamp(-1.0, 1.0);
        self.rudder = self.rudder.clamp(-1.0, 1.0);
        self.throttle = self.throttle.clamp(-0.35, 1.0);
        self.collective = self.collective.clamp(0.0, 1.0);
        self.prop_lever = self.prop_lever.clamp(0.0, 1.0);
        self.mixture = self.mixture.clamp(0.0, 1.0);
        self.flaps = self.flaps.clamp(0.0, 1.0);
        self.spoilers = self.spoilers.clamp(0.0, 1.0);
        self.brake_left = self.brake_left.clamp(0.0, 1.0);
        self.brake_right = self.brake_right.clamp(0.0, 1.0);
        self.trim_pitch = self.trim_pitch.clamp(-1.0, 1.0);
        self.trim_roll = self.trim_roll.clamp(-1.0, 1.0);
        self.trim_yaw = self.trim_yaw.clamp(-1.0, 1.0);
        Ok(self)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TerrainSample {
    /// Terrain height above datum in meters (`up` positive; NED `z_ground = -elevation_m`).
    pub elevation_m: f64,
    /// Surface normal in NED frame (pointing up, so `z < 0`).
    pub normal_ned: DVec3,
    /// Surface rolling friction multiplier (1.0 paved asphalt, ~2.2 turf, ~1.8 gravel, 5.0 water).
    pub friction_scale: f64,
    /// True if position lies on a paved/marked runway or helipad surface.
    pub on_prepared_surface: bool,
    pub is_water: bool,
}

impl Default for TerrainSample {
    fn default() -> Self {
        Self {
            elevation_m: 0.0,
            normal_ned: DVec3::new(0.0, 0.0, -1.0),
            friction_scale: 1.0,
            on_prepared_surface: true,
            is_water: false,
        }
    }
}

/// Abstract terrain query interface decoupling `wd-sim` from scenery tile storage.
pub trait TerrainSurfaceQuery {
    fn sample_ned(&self, north_m: f64, east_m: f64) -> TerrainSample;
}

/// Deterministic flat ground fixture used in isolated physics & JSBSim reference tests.
#[derive(Debug, Clone, Copy)]
pub struct FlatTerrain {
    pub elevation_m: f64,
}

impl TerrainSurfaceQuery for FlatTerrain {
    fn sample_ned(&self, _north_m: f64, _east_m: f64) -> TerrainSample {
        TerrainSample {
            elevation_m: self.elevation_m,
            normal_ned: DVec3::new(0.0, 0.0, -1.0),
            friction_scale: 1.0,
            on_prepared_surface: true,
            is_water: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GearContactTelemetry {
    pub name: String,
    pub compression_m: f64,
    pub normal_force_n: f64,
    pub on_ground: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigidBodyState {
    pub pos_ned_m: DVec3,
    pub vel_ned_mps: DVec3,
    pub attitude: DQuat,
    pub omega_body_rps: DVec3,
    pub fuel_left_kg: f64,
    pub fuel_right_kg: f64,
    pub fuel_aux_kg: f64,
    pub payload_kg: f64,
    pub battery_charge_ah: f64,
    pub bus_volts: f64,
    pub engine_spool: f64,
    pub prop_rpm: f64,
    pub prop_azimuth_rad: f64,
    pub rotor_rpm: f64,
    pub rotor_azimuth_rad: f64,
    pub flaps_actual: f64,
    pub gear_actual: f64,
    pub spoilers_actual: f64,
    pub sim_time_s: f64,
    pub tick_count: u64,
    pub airborne_time_s: f64,
    pub on_ground: bool,
    pub crash: CrashReason,
}

impl RigidBodyState {
    pub fn total_fuel_kg(&self) -> f64 {
        self.fuel_left_kg + self.fuel_right_kg + self.fuel_aux_kg
    }

    pub fn altitude_msl_m(&self) -> f64 {
        -self.pos_ned_m.z
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimTelemetry {
    pub sim_time_s: f64,
    pub tick_count: u64,
    pub altitude_msl_ft: f64,
    pub altitude_agl_ft: f64,
    pub ground_speed_kt: f64,
    pub tas_kt: f64,
    pub ias_kt: f64,
    pub mach: f64,
    pub vsi_fpm: f64,
    pub alpha_deg: f64,
    pub beta_deg: f64,
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub heading_true_deg: f64,
    pub load_factor_g: f64,
    pub engine_power_pct: f64,
    pub fuel_flow_kgph: f64,
    pub fuel_remaining_kg: f64,
    pub rotor_rpm_pct: f64,
    pub stall_warning: bool,
    pub vrs_warning: bool,
    pub overspeed_warning: bool,
    pub low_rotor_rpm_warning: bool,
    pub on_ground: bool,
    pub on_prepared_surface: bool,
    pub gear_contacts: Vec<GearContactTelemetry>,
    pub total_mechanical_energy_j: f64,
    pub crash: CrashReason,
}

impl SimTelemetry {
    pub fn compute_energy_summary(&self) -> f64 {
        self.total_mechanical_energy_j
    }

    pub fn altitude_agl_m(&self) -> f64 {
        self.altitude_agl_ft / M_TO_FT
    }

    pub fn ias_mps(&self) -> f64 {
        self.ias_kt / MPS_TO_KT
    }
}
