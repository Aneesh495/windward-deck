//! Post-flight and real-time engineering diagnostics for Windward Deck:
//! causal system fault-tree attribution, Monte-Carlo crosswind touchdown dispersion sweeps,
//! stabilized approach energy gates, and Palmgren-Miner structural fatigue accounting.

pub mod fault_tree;
pub mod monte_carlo;
pub mod stabilized_approach;
pub mod structural_fatigue;

pub use fault_tree::{
    analyze_fault_tree, CausalFaultNode, FaultSeverity, FaultTreeReport, SystemAnomalyEvent,
};
pub use monte_carlo::{
    run_crosswind_dispersion_campaign, DispersionCampaignConfig, DispersionCampaignReport,
    DispersionTrialOutcome,
};
pub use stabilized_approach::{
    evaluate_stabilized_approach, render_approach_profile_svg, ApproachGateResult,
    StabilizedApproachReport, StabilizedGateHeight,
};
pub use structural_fatigue::{
    accumulate_structural_fatigue, ComponentFatigueSummary, FatigueMaintenanceStatus,
    StructuralFatigueReport,
};
