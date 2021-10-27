//! Black-box Flight Data Recorder, Tacview ACMI 2.2 exporter, GDL90 encoder, and phase analyzer.

pub mod acmi;
pub mod fdr;
pub mod flight_envelope_profiler;
pub mod gdl90;
pub mod phase_analyzer;

pub use acmi::export_tacview_acmi;
pub use fdr::{FdrSample, FlightDataRecorder};
pub use flight_envelope_profiler::{
    export_fdr_kml, profile_fdr_energy_envelope, EnergyProfilePoint,
    FlightEnvelopeProfileSummary,
};
pub use gdl90::{encode_heartbeat, encode_ownship_report, frame_gdl90_packet, gdl90_crc16};
pub use phase_analyzer::{classify_sample_phase, summarize_fdr, FlightPhase, FlightPhaseSummary};
