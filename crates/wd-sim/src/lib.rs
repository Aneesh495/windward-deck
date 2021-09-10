//! 120 Hz 6-DoF civilian fixed-wing and rotary-wing flight simulation core.

pub mod autopilot;
pub mod failures;
pub mod fixed_wing;
pub mod flight_envelope;
pub mod ground;
pub mod ground_handling;
pub mod hazards;
pub mod integrator;
pub mod jsbsim_ref;
pub mod rotorcraft;
pub mod state;
pub mod systems;

pub use autopilot::{solve_steady_trim, AutopilotConfig, DigitalAutopilot, LateralApMode, TrimSolution, VerticalApMode};
pub use failures::FailureState;
pub use flight_envelope::{evaluate_flight_envelope, EnvelopeAssessment, EnvelopeStatus};
pub use hazards::{MicroburstCell, WakeVortexTube, WeatherHazardField};
pub use ground_handling::{
    GroundHandlingForces, GroundHandlingState, GroundServiceMode,
};
pub use integrator::{FlightSimulator, SimSnapshot, FIXED_SIM_DT};
pub use jsbsim_ref::{run_jsbsim_reference_suite, JsbsimCaseResult, JsbsimReferenceReport};
pub use state::{
    ControlInputs, CrashReason, FlatTerrain, GearContactTelemetry, RigidBodyState, SimError,
    SimProfile, SimTelemetry, TerrainSample, TerrainSurfaceQuery, TimeAccel,
};
pub use systems::{AircraftSystemsState, FuelSelector, SystemsEffects};
