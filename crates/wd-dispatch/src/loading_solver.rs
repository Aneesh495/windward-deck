//! Automatic payload/CG distributor balancing pilot, passengers, and cargo into legal W&B envelope.

use serde::{Deserialize, Serialize};
use wd_aircraft::{AircraftSpec, WeightBalanceEvaluation, WeightBalanceManifest};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoLoadResult {
    pub requested_payload_kg: f64,
    pub loaded_payload_kg: f64,
    pub trimmed_by_cg_or_mtow: bool,
    pub manifest: WeightBalanceManifest,
    pub evaluation: WeightBalanceEvaluation,
}

/// Distributes `requested_payload_kg` and fuel load into `AircraftSpec` stations while respecting MTOW & CG bounds.
pub fn auto_balance_payload(
    spec: &AircraftSpec,
    requested_payload_kg: f64,
    fuel_fraction: f64,
) -> AutoLoadResult {
    let mut manifest = WeightBalanceManifest::default_for_aircraft(spec);
    let frac = fuel_fraction.clamp(0.05, 1.0);
    let fl = spec.fuel.left_capacity_kg * frac;
    let fr = spec.fuel.right_capacity_kg * frac;
    let fa = spec.fuel.aux_capacity_kg * frac;

    let max_payload_mtow = (spec.mass.max_takeoff_mass_kg - spec.mass.empty_mass_kg - fl - fr - fa).max(0.0);
    let mut target = requested_payload_kg.clamp(0.0, max_payload_mtow);
    let mut trimmed = target < requested_payload_kg - 0.5;

    // Distribute across stations up to each station's limit
    for _attempt in 0..8 {
        let mut remaining = target;
        let n_stations = manifest.stations.len().max(1);
        for (i, st) in manifest.stations.iter_mut().enumerate() {
            let share = if i + 1 == n_stations {
                remaining
            } else {
                (remaining * 0.55).min(st.max_mass_kg)
            };
            let assigned = share.clamp(0.0, st.max_mass_kg);
            st.default_mass_kg = assigned;
            remaining = (remaining - assigned).max(0.0);
        }
        let eval = manifest.evaluate(spec, fl, fr, fa);
        if eval.flight_legal {
            return AutoLoadResult {
                requested_payload_kg,
                loaded_payload_kg: target - remaining,
                trimmed_by_cg_or_mtow: trimmed || remaining > 0.5,
                manifest,
                evaluation: eval,
            };
        }
        target *= 0.88;
        trimmed = true;
    }

    let final_eval = manifest.evaluate(spec, fl, fr, fa);
    let loaded: f64 = manifest.stations.iter().map(|s| s.default_mass_kg).sum();
    AutoLoadResult {
        requested_payload_kg,
        loaded_payload_kg: loaded,
        trimmed_by_cg_or_mtow: true,
        manifest,
        evaluation: final_eval,
    }
}
