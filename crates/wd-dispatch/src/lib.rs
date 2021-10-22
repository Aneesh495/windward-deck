//! Flight dispatch release builder, auto CG payload loader, runway margin auditor, and ICAO FPL.

pub mod alternate_and_etops;
pub mod flight_release;
pub mod icao_fpl;
pub mod loading_solver;

pub use alternate_and_etops::{
    analyze_diversion_and_etp, find_compatible_airports, AlternateCandidate,
    EqualTimePointAnalysis,
};
pub use flight_release::{build_dispatch_release, DispatchRelease, RunwayMarginCheck};
pub use icao_fpl::format_icao_fpl;
pub use loading_solver::{auto_balance_payload, AutoLoadResult};
