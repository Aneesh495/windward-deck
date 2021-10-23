//! Cockpit instrumentation, checklists, annotations, accessibility, and camera controller.

pub mod annunciator_logic;
pub mod avionics;
pub mod camera;
pub mod checklist;
pub mod instruments;
pub mod mfd_pages;
pub mod tcas_and_terrain_radar;

pub use annunciator_logic::{CasManager, CasMessage, CasSeverity};
pub use avionics::{AvionicsSuite, FlightDirectorCue, VSpeedBug};
pub use camera::{CameraMode, CameraPose, CockpitCamera};
pub use checklist::{ChecklistItem, ChecklistPhase, ChecklistState};
pub use instruments::{
    AccessibilitySettings, AnnunciatorAlert, CockpitInstruments, InstrumentAnnotation,
};
pub use mfd_pages::{
    compute_nearest_airports, EngineSystemPage, NearestAirportEntry, TripPerformanceSummary,
};
pub use tcas_and_terrain_radar::{
    scan_forward_taws_radar, MfdTawsSweepReport, TawsBandColor, VsdTerrainSliceSample,
};
