//! Versioned aircraft configuration schema and strict validation rules.

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;
use wd_math::{DMat3, DVec3, Table1D, Table2D};

pub const CURRENT_AIRCRAFT_SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum AircraftError {
    #[error("unsupported aircraft config version {found}, expected {expected}")]
    UnsupportedVersion { found: u32, expected: u32 },
    #[error("invalid aircraft field '{field}': {reason}")]
    InvalidSpec { field: &'static str, reason: String },
    #[error("math validation error in '{field}': {source}")]
    TableError {
        field: &'static str,
        #[source]
        source: wd_math::MathError,
    },
    #[error("unknown aircraft id '{id}'")]
    UnknownAircraft { id: String },
    #[error("glTF generation/validation error: {0}")]
    GltfError(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ConfigVersion {
    pub major: u32,
}

impl Default for ConfigVersion {
    fn default() -> Self {
        Self {
            major: CURRENT_AIRCRAFT_SCHEMA_VERSION,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AircraftFamily {
    Trainer,
    Turboprop,
    Glider,
    RegionalJet,
    LightRotorcraft,
    UtilityRotorcraft,
}

impl AircraftFamily {
    pub fn is_rotorcraft(self) -> bool {
        matches!(self, Self::LightRotorcraft | Self::UtilityRotorcraft)
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Trainer => "Single-Engine Piston Trainer",
            Self::Turboprop => "Utility Turboprop",
            Self::Glider => "High-Performance Sailplane",
            Self::RegionalJet => "Twin-Engine Regional Jet",
            Self::LightRotorcraft => "Light Piston Helicopter",
            Self::UtilityRotorcraft => "Twin-Turbine Utility Helicopter",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MassInertiaSpec {
    pub empty_mass_kg: f64,
    pub default_payload_kg: f64,
    pub max_takeoff_mass_kg: f64,
    /// Principal & product inertia tensor components in kg*m^2 (FRD body axes).
    pub ixx_kgm2: f64,
    pub iyy_kgm2: f64,
    pub izz_kgm2: f64,
    pub ixz_kgm2: f64,
    /// Center of gravity offset relative to aerodynamic datum (meters, FRD).
    pub cg_offset_m: DVec3,
}

impl MassInertiaSpec {
    pub fn total_mass_kg(&self, fuel_kg: f64, payload_kg: f64) -> f64 {
        self.empty_mass_kg + fuel_kg + payload_kg
    }

    pub fn inertia_matrix(&self) -> DMat3 {
        DMat3::from_inertia(self.ixx_kgm2, self.iyy_kgm2, self.izz_kgm2, self.ixz_kgm2)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EngineKind {
    PistonProp,
    Turboprop,
    Turbofan,
    UnpoweredGlider,
    PistonRotor,
    TurboshaftRotor,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PropulsionSpec {
    pub kind: EngineKind,
    pub engine_count: u8,
    pub max_power_watts: f64,
    pub max_static_thrust_n: f64,
    pub prop_diameter_m: f64,
    pub prop_efficiency_nominal: f64,
    /// Fuel burn rate at max continuous power (kg/s total across engines).
    pub max_fuel_flow_kgps: f64,
    /// Spool/throttle lag time constant in seconds.
    pub spool_tau_s: f64,
    /// Supports propeller beta/reverse thrust on ground.
    pub has_reverse_thrust: bool,
    /// Critical density altitude lapse exponent.
    pub altitude_lapse_exp: f64,
    /// Propeller torque / P-factor scalar (0 for jet/glider).
    pub torque_reaction_factor: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RotorSpec {
    pub main_rotor_radius_m: f64,
    pub blade_count: u8,
    pub blade_chord_m: f64,
    pub nominal_rpm: f64,
    pub min_autorot_rpm: f64,
    pub max_overspeed_rpm: f64,
    /// Polar moment of inertia of main rotor assembly (kg*m^2).
    pub rotor_inertia_kgm2: f64,
    /// Profile drag coefficient Cd0 of rotor blades.
    pub blade_cd0: f64,
    /// Lift curve slope a0 (1/rad) of rotor airfoil.
    pub blade_lift_slope: f64,
    pub collective_min_deg: f64,
    pub collective_max_deg: f64,
    pub max_cyclic_tilt_deg: f64,
    pub tail_rotor_arm_m: f64,
    pub tail_rotor_max_thrust_n: f64,
    /// Mast offset above CG (meters, negative Z in FRD).
    pub mast_offset_m: DVec3,
    /// Longitudinal/lateral cyclic flapping stiffness (Nm/rad).
    pub flapping_stiffness_nm_rad: f64,
    /// Whether this rotorcraft includes stability augmentation in Assisted mode.
    pub has_sas_channel: bool,
    /// Vortex Ring State vertical descent threshold (m/s, positive down) at low airspeed.
    pub vrs_descent_threshold_mps: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AeroTables {
    /// Wing reference area (m^2) or fuselage equivalent area for rotorcraft.
    pub wing_area_m2: f64,
    /// Wing span (m).
    pub wing_span_m: f64,
    /// Mean aerodynamic chord (m).
    pub mean_chord_m: f64,
    /// Lift coefficient CL(alpha_deg, flap_norm).
    pub cl_alpha_flap: Table2D,
    /// Drag coefficient CD(alpha_deg, flap_norm).
    pub cd_alpha_flap: Table2D,
    /// Pitching moment coefficient Cm(alpha_deg).
    pub cm_alpha: Table1D,
    /// Induced drag factor K = 1 / (pi * AR * e).
    pub induced_drag_k: f64,
    /// Mach wave drag onset (for jets/high-speed turboprops).
    pub mach_crit: f64,
    /// Control derivatives (per rad deflection or normalized command).
    pub cl_da: f64,
    pub cm_de: f64,
    pub cn_dr: f64,
    pub cy_beta: f64,
    pub cl_beta: f64,
    pub cn_beta: f64,
    /// Angular rate damping derivatives.
    pub cl_p: f64,
    pub cm_q: f64,
    pub cn_r: f64,
    /// Ground-effect maximum lift boost fraction at h=0.
    pub ground_effect_lift_boost: f64,
    /// Gear-down parasitic drag increment.
    pub gear_drag_delta_cd: f64,
    /// Airbrake/spoiler drag increment (used on glider/jet).
    pub spoiler_drag_delta_cd: f64,
    pub spoiler_lift_delta_cl: f64,
    /// Stall angle of attack (deg) for stall warning & buffet.
    pub stall_alpha_deg: f64,
    /// Maximum flap detent count (e.g., 3 for 0/10/20/30, 0 for rotorcraft).
    pub flap_detents_deg: Vec<f64>,
    pub has_retractable_gear: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GearPointSpec {
    pub name: String,
    /// Contact point in body FRD frame (meters) when strut is fully extended.
    pub pos_body_m: DVec3,
    pub strut_travel_m: f64,
    pub spring_n_per_m: f64,
    pub damper_ns_per_m: f64,
    pub rolling_mu: f64,
    pub braking_mu: f64,
    pub lateral_mu: f64,
    pub steerable: bool,
    pub max_steering_deg: f64,
    pub is_skid: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LandingGearSpec {
    pub points: Vec<GearPointSpec>,
    pub max_touchdown_sink_mps: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FuelSpec {
    pub left_capacity_kg: f64,
    pub right_capacity_kg: f64,
    pub aux_capacity_kg: f64,
    pub default_fraction: f64,
}

impl FuelSpec {
    pub fn total_capacity_kg(&self) -> f64 {
        self.left_capacity_kg + self.right_capacity_kg + self.aux_capacity_kg
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ElectricalSpec {
    pub bus_nominal_volts: f64,
    pub battery_capacity_ah: f64,
    pub alternator_max_amps: f64,
    pub avionics_load_amps: f64,
    pub lights_load_amps: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CockpitLimits {
    pub vs0_kt: f64,
    pub vs1_kt: f64,
    pub vr_kt: f64,
    pub vx_kt: f64,
    pub vy_kt: f64,
    pub vfe_kt: f64,
    pub vno_kt: f64,
    pub vne_kt: f64,
    pub max_g_pos: f64,
    pub max_g_neg: f64,
    pub cockpit_eye_body_m: DVec3,
    pub chase_distance_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProvenanceRecord {
    pub asset_id: String,
    pub author: String,
    pub license: String,
    pub source_note: String,
    pub reference_url: String,
    pub spec_sha256: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AircraftSpec {
    pub schema_version: ConfigVersion,
    pub id: String,
    pub display_name: String,
    pub icao_type_designator: String,
    pub family: AircraftFamily,
    pub description: String,
    pub mass: MassInertiaSpec,
    pub propulsion: PropulsionSpec,
    pub rotor: Option<RotorSpec>,
    pub aero: AeroTables,
    pub gear: LandingGearSpec,
    pub fuel: FuelSpec,
    pub electrical: ElectricalSpec,
    pub limits: CockpitLimits,
    pub provenance: ProvenanceRecord,
}

impl AircraftSpec {
    /// Computes deterministic SHA-256 of the core flight & mass parameters (excluding `spec_sha256` itself).
    pub fn compute_canonical_sha256(&self) -> String {
        let mut clone = self.clone();
        clone.provenance.spec_sha256.clear();
        let bytes = serde_json::to_vec(&clone).unwrap_or_default();
        let mut hasher = Sha256::new();
        hasher.update(&bytes);
        let digest = hasher.finalize();
        digest.iter().map(|b| format!("{:02x}", b)).collect()
    }

    /// Rejects invalid, incomplete, or physically inconsistent aircraft configurations before simulation mutates state.
    pub fn validate(&self) -> Result<(), AircraftError> {
        if self.schema_version.major != CURRENT_AIRCRAFT_SCHEMA_VERSION {
            return Err(AircraftError::UnsupportedVersion {
                found: self.schema_version.major,
                expected: CURRENT_AIRCRAFT_SCHEMA_VERSION,
            });
        }
        if self.id.trim().is_empty() {
            return Err(AircraftError::InvalidSpec {
                field: "id",
                reason: "aircraft id cannot be empty".into(),
            });
        }
        if self.mass.empty_mass_kg <= 0.0
            || self.mass.max_takeoff_mass_kg < self.mass.empty_mass_kg
            || self.mass.default_payload_kg < 0.0
        {
            return Err(AircraftError::InvalidSpec {
                field: "mass",
                reason: "invalid empty/payload/MTOW bounds".into(),
            });
        }
        if self.mass.ixx_kgm2 <= 0.0 || self.mass.iyy_kgm2 <= 0.0 || self.mass.izz_kgm2 <= 0.0 {
            return Err(AircraftError::InvalidSpec {
                field: "mass.inertia",
                reason: "principal moments of inertia must be strictly positive".into(),
            });
        }
        self.mass.inertia_matrix().try_inverse().map_err(|_| AircraftError::InvalidSpec {
            field: "mass.inertia_matrix",
            reason: "inertia tensor must be invertible".into(),
        })?;

        if self.aero.wing_area_m2 <= 0.0 || self.aero.wing_span_m <= 0.0 || self.aero.mean_chord_m <= 0.0 {
            return Err(AircraftError::InvalidSpec {
                field: "aero.geometry",
                reason: "reference wing area, span, and chord must be positive".into(),
            });
        }
        self.aero
            .cl_alpha_flap
            .validate()
            .map_err(|source| AircraftError::TableError {
                field: "aero.cl_alpha_flap",
                source,
            })?;
        self.aero
            .cd_alpha_flap
            .validate()
            .map_err(|source| AircraftError::TableError {
                field: "aero.cd_alpha_flap",
                source,
            })?;
        self.aero
            .cm_alpha
            .validate()
            .map_err(|source| AircraftError::TableError {
                field: "aero.cm_alpha",
                source,
            })?;

        if self.family.is_rotorcraft() {
            let rotor = self.rotor.as_ref().ok_or_else(|| AircraftError::InvalidSpec {
                field: "rotor",
                reason: "rotorcraft family must define RotorSpec".into(),
            })?;
            if rotor.main_rotor_radius_m <= 1.0
                || rotor.nominal_rpm <= 50.0
                || rotor.rotor_inertia_kgm2 <= 1.0
                || rotor.min_autorot_rpm >= rotor.nominal_rpm
                || rotor.max_overspeed_rpm <= rotor.nominal_rpm
            {
                return Err(AircraftError::InvalidSpec {
                    field: "rotor",
                    reason: "invalid rotor geometry, inertia, or RPM envelope".into(),
                });
            }
        } else if self.propulsion.kind != EngineKind::UnpoweredGlider
            && self.propulsion.max_power_watts <= 0.0
            && self.propulsion.max_static_thrust_n <= 0.0
        {
            return Err(AircraftError::InvalidSpec {
                field: "propulsion",
                reason: "powered fixed-wing aircraft must define positive power or thrust".into(),
            });
        }

        if self.gear.points.len() < 2 {
            return Err(AircraftError::InvalidSpec {
                field: "gear.points",
                reason: "at least two contact gear/skid points are required".into(),
            });
        }
        for gp in &self.gear.points {
            if gp.spring_n_per_m <= 0.0 || gp.damper_ns_per_m <= 0.0 || gp.strut_travel_m <= 0.0 {
                return Err(AircraftError::InvalidSpec {
                    field: "gear.points",
                    reason: format!("contact point '{}' has non-positive spring/damper/travel", gp.name),
                });
            }
        }
        if self.limits.vne_kt <= self.limits.vno_kt || self.limits.vs1_kt < 0.0 {
            return Err(AircraftError::InvalidSpec {
                field: "limits",
                reason: "invalid V-speed ordering".into(),
            });
        }
        if self.provenance.license.trim().is_empty() || self.provenance.author.trim().is_empty() {
            return Err(AircraftError::InvalidSpec {
                field: "provenance",
                reason: "aircraft provenance must specify author and license".into(),
            });
        }
        Ok(())
    }
}
