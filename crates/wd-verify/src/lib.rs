//! G01-G06 acceptance verification suite, provenance manifest, benchmarks, and negative controls.

pub mod acceptance;
pub mod benchmarks;
pub mod gates;
pub mod neg_controls;
pub mod provenance;
pub mod verifier;

pub use acceptance::{generate_acceptance_bundle, read_sha256_manifest, write_sha256_manifest, AcceptanceBundleResult};
pub use benchmarks::{
    run_benchmark_suite, run_gpu_render_bench, run_headless_sim_bench, run_scenery_streaming_bench,
    run_soft_render_bench, GpuRenderBenchResult, HeadlessSimBenchResult, PerformanceSuiteReport,
    SceneryStreamingBenchResult, SoftRenderBenchResult,
};
pub use gates::{run_all_gates, AcceptanceReport, GateResult};
pub use neg_controls::{run_negative_controls_suite, NegativeControlResult, NegativeControlsSuiteReport};
pub use provenance::{is_approved_license, AssetProvenanceEntry, ProvenanceManifest};
pub use verifier::{verify_acceptance_bundle, VerificationAuditSummary};
