//! Flight school lessons, 24 authored campaign missions, evaluation, checkpointing, and pilot driver.

pub mod campaign_ext;
pub mod catalog;
pub mod debrief;
pub mod flight_plan_missions;
pub mod pilot;
pub mod runner;
pub mod state;

pub use catalog::{all_missions, get_mission_by_id, MissionCategory, MissionSpec, StartMode, WaypointGate};
pub use debrief::{FlightDebrief, FlightDebriefTracker};
pub use flight_plan_missions::{build_custom_circuit_mission, CustomSortieRequest};
pub use pilot::{run_demonstration_fixed_wing_crosswind, run_demonstration_helicopter_hover, AutoFlightPilot};
pub use runner::{MissionCheckpoint, MissionOutcome, MissionRunner};
pub use state::{CampaignProgress, MissionError, MissionStatus};
