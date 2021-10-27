//! Air Traffic Control phraseology, closed-pattern AI traffic, runway incursion alerts, and TCAS.

pub mod phraseology;
pub mod radar_vectoring;
pub mod tcas;
pub mod traffic;

pub use phraseology::{AtcController, AtcFacility, AtcInstruction, ClearanceKind, FlightRules};
pub use radar_vectoring::{
    compute_tracon_approach_vector, evaluate_terminal_separation, RadarVectorLeg,
    SeparationMonitorResult, TraconVectorCommand,
};
pub use tcas::{evaluate_tcas, TcasAdvisory, TcasLevel};
pub use traffic::{PatternLeg, RunwayIncursionAlert, TrafficAircraft, TrafficPatternManager};
