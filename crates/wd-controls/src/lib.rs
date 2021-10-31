//! Input mapping, HOTAS calibration, controller disconnect recovery, free-look, and deterministic replay.

pub mod binding;
pub mod calibration;
pub mod force_feedback;
pub mod headtrack;
pub mod macro_recorder;
pub mod presets;
pub mod replay;

pub use binding::{
    AxisCurve, ControlAxis, ControlBindingProfile, ControlError, DeviceKind, HotasAction,
};
pub use calibration::{CalibrationReport, CalibrationWizard, ControllerHealthMonitor, ControllerStatus};
pub use force_feedback::{compute_force_feedback, ForceFeedbackFrame};
pub use headtrack::HeadLookState;
pub use macro_recorder::CockpitInputConditioner;
pub use presets::{diagnose_axis_curve, AxisCurveDiagnostics, HardwarePresetTemplate};
pub use replay::{FlightRecorder, FlightReplay, ReplayFrameDelta, ReplayReport};
