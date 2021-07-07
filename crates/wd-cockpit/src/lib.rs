//! Cockpit instrumentation, checklists, annotations, accessibility, and camera controller.

pub mod avionics;
pub mod camera;
pub mod checklist;
pub mod instruments;

pub use avionics::{AvionicsSuite, FlightDirectorCue, VSpeedBug};
pub use camera::{CameraMode, CameraPose, CockpitCamera};
pub use checklist::{ChecklistItem, ChecklistPhase, ChecklistState};
pub use instruments::{
    AccessibilitySettings, AnnunciatorAlert, CockpitInstruments, InstrumentAnnotation,
};
