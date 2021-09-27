//! Mathematical foundations for Windward Deck.
//!
//! Conventions used throughout the simulator:
//! - Rigid-body physics uses double precision (`f64`) in a North-East-Down (NED)
//!   local tangent plane and body Forward-Right-Down (FRD) axes.
//! - Rendering (`Mat4`, `Vec3`) uses single precision (`f32`) in a right-handed
//!   world-rebased East-Up-South or Y-up local camera space with explicit adapter helpers.

pub mod atmosphere;
pub mod geo;
pub mod geodesy_ext;
pub mod mat4;
pub mod quat;
pub mod table;
pub mod vec;

pub use atmosphere::{AtmosphereSample, AtmosphereState, DrydenTurbulence, ThermalCell, WindField};
pub use geo::{GeoPoint, LocalTangentFrame, RebaseFrame, WorldOrigin};
pub use geodesy_ext::{
    catmull_rom_vec3, interpolate_great_circle, rhumb_heading_and_nm, solar_ephemeris_deg,
};
pub use mat4::Mat4;
pub use quat::{DMat3, DQuat, EulerAngles};
pub use table::{ExtrapolationMode, Table1D, Table2D};
pub use vec::{DVec3, Vec3, Vec4};

use thiserror::Error;

pub const PI: f64 = std::f64::consts::PI;
pub const DEG_TO_RAD: f64 = PI / 180.0;
pub const RAD_TO_DEG: f64 = 180.0 / PI;
pub const FT_TO_M: f64 = 0.3048;
pub const M_TO_FT: f64 = 1.0 / 0.3048;
pub const KT_TO_MPS: f64 = 1852.0 / 3600.0;
pub const MPS_TO_KT: f64 = 3600.0 / 1852.0;
pub const NM_TO_M: f64 = 1852.0;
pub const M_TO_NM: f64 = 1.0 / 1852.0;
pub const LBS_TO_KG: f64 = 0.45359237;
pub const KG_TO_LBS: f64 = 1.0 / 0.45359237;
pub const SLUG_FT2_TO_KG_M2: f64 = 1.3558179483314;
pub const HP_TO_WATTS: f64 = 745.6998715822702;
pub const GRAVITY_MPS2: f64 = 9.80665;
pub const PA_PER_INHG: f64 = 3386.38866667;

/// Errors returned by mathematical and tabular validation routines.
#[derive(Debug, Error, Clone, PartialEq)]
pub enum MathError {
    #[error("non-finite numeric value in {context}")]
    NonFinite { context: &'static str },
    #[error("empty lookup table '{name}'")]
    EmptyTable { name: &'static str },
    #[error("lookup table '{name}' axis is not strictly increasing at index {index}")]
    UnsortedBreakpoints { name: &'static str, index: usize },
    #[error("lookup table '{name}' dimension mismatch: expected {expected}, got {actual}")]
    DimensionMismatch {
        name: &'static str,
        expected: usize,
        actual: usize,
    },
    #[error("singular matrix or zero-norm vector in {context}")]
    DegenerateInput { context: &'static str },
    #[error("latitude {lat_deg} out of valid range [-90, 90]")]
    InvalidLatitude { lat_deg: f64 },
}

/// Validates that a scalar is finite.
#[inline]
pub fn check_finite(val: f64, context: &'static str) -> Result<f64, MathError> {
    if val.is_finite() {
        Ok(val)
    } else {
        Err(MathError::NonFinite { context })
    }
}

/// Wraps an angle in radians into [-pi, pi).
#[inline]
pub fn wrap_pi(angle_rad: f64) -> f64 {
    let two_pi = 2.0 * PI;
    let mut a = (angle_rad + PI).rem_euclid(two_pi) - PI;
    if a >= PI {
        a -= two_pi;
    }
    a
}

/// Wraps an angle in degrees into [0, 360).
#[inline]
pub fn wrap_360(angle_deg: f64) -> f64 {
    angle_deg.rem_euclid(360.0)
}
