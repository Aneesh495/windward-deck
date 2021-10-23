//! Navigation database, VOR/ILS/DME radio stack, flight planning, and procedures.

pub mod airways;
pub mod atis;
pub mod flight_plan;
pub mod fms;
pub mod holding;
pub mod navaids;
pub mod performance_vnav;
pub mod procedures;
pub mod procedures_ext;
pub mod radio;

pub use airways::{
    estimate_magnetic_variation_deg, true_to_magnetic_deg, AirwayFix, AirwayNetwork,
    AirwaySegment, RoutePlanSummary,
};
pub use atis::AtisBroadcast;
pub use flight_plan::{FlightPlan, LegProgress, NavLeg, NavWaypoint};
pub use fms::{FlightManagementSystem, FmsGuidanceOutput};
pub use holding::{
    compute_dme_arc_steer_deg, compute_vnav_required_vsi_fpm, HoldEntryProcedure,
    HoldTurnDirection, HoldingGuidance, HoldingPatternSpec,
};
pub use navaids::{
    all_navaids, navaids_for_region, radio_frequencies_for_airport, NavaidKind, NavaidSpec,
    RadioFrequencySet,
};
pub use performance_vnav::{
    compute_vnav_tod, evaluate_rnp_containment, optimize_cruise_altitude, CruiseAltitudeCandidate,
    RnpContainmentStatus, VnavDescentProfile,
};
pub use procedures::{procedures_for_airport, ApproachProcedure, ProcedureLeg, ProcedureType};
pub use procedures_ext::{
    build_all_airport_msas, compute_quadrant_msa, terminal_procedures_for_airport, QuadrantMsa,
    TerminalFixConstraint, TerminalProcKind, TerminalProcedureSpec,
};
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
