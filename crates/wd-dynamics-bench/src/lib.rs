//! Fleet aerodynamic polar, climb power, rotorcraft ceiling sweep, and POH calibration suite.

pub mod comparator;
pub mod polar_extractor;
pub mod rotor_sweep;

pub use comparator::{run_fleet_poh_calibration, FleetCalibrationCheck};
pub use polar_extractor::{
    evaluate_excess_power_curve, extract_fixed_wing_polar, render_polar_svg, AeroPolarPoint,
    ExcessPowerPoint, FixedWingPolarReport,
};
pub use rotor_sweep::{
    sweep_rotorcraft_envelope, AutorotationBucketPoint, RotorHoverCeilingPoint,
    RotorcraftPerformanceSweep,
};
