//! Flight dispatch release builder, auto CG payload loader, runway margin auditor, and ICAO FPL.

pub mod flight_release;
pub mod icao_fpl;
pub mod loading_solver;

pub use flight_release::{build_dispatch_release, DispatchRelease, RunwayMarginCheck};
pub use icao_fpl::format_icao_fpl;
pub use loading_solver::{auto_balance_payload, AutoLoadResult};
