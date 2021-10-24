//! G01-G06 acceptance verification suite, provenance manifest, benchmarks, and negative controls.

pub mod acceptance;
pub mod benchmarks;
pub mod flight_engineering_gate;
pub mod gates;
pub mod invariants_math;
pub mod neg_controls;
pub mod provenance;
pub mod report_md;
pub mod soak_and_edge;
pub mod verifier;

pub use acceptance::{generate_acceptance_bundle, read_sha256_manifest, write_sha256_manifest, AcceptanceBundleResult};
pub use benchmarks::{
    run_benchmark_suite, run_gpu_render_bench, run_headless_sim_bench, run_scenery_streaming_bench,
    run_soft_render_bench, GpuRenderBenchResult, HeadlessSimBenchResult, PerformanceSuiteReport,
    SceneryStreamingBenchResult, SoftRenderBenchResult,
};
pub use flight_engineering_gate::{
    generate_engineering_artifacts, verify_engineering_artifacts, EngineeringBundleReport,
};
pub use gates::{run_all_gates, AcceptanceReport, GateResult};
pub use invariants_math::{verify_math_and_table_invariants, MathInvariantsReport};
pub use neg_controls::{run_negative_controls_suite, NegativeControlResult, NegativeControlsSuiteReport};
pub use provenance::{is_approved_license, AssetProvenanceEntry, ProvenanceManifest};
pub use report_md::write_markdown_and_csv_summaries;
pub use soak_and_edge::{run_extended_cross_crate_verification, ExtendedSoakSummary};
pub use verifier::{verify_acceptance_bundle, VerificationAuditSummary};
