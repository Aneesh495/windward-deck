//! Navigation database, VOR/ILS/DME radio stack, flight planning, and procedures.

pub mod flight_plan;
pub mod navaids;
pub mod procedures;
pub mod radio;

pub use flight_plan::{FlightPlan, LegProgress, NavLeg, NavWaypoint};
pub use navaids::{all_navaids, navaids_for_region, NavaidKind, NavaidSpec, RadioFrequencySet};
pub use procedures::{procedures_for_airport, ApproachProcedure, ProcedureLeg, ProcedureType};
pub use radio::{CdiState, NavComRadioStack, ToFromFlag, TransponderMode};

use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum NavError {
    #[error("invalid navigation frequency {freq_mhz:.3} MHz")]
    InvalidFrequency { freq_mhz: f64 },
    #[error("unknown navaid identifier '{0}'")]
    UnknownNavaid(String),
    #[error("invalid flight plan: {0}")]
    InvalidFlightPlan(String),
    #[error("math error: {0}")]
    Math(#[from] wd_math::MathError),
}
