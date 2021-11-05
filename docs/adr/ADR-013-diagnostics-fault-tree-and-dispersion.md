# ADR-013: Causal Fault-Tree Attribution, Monte-Carlo Dispersion, and Structural Fatigue Diagnostics

- Status: Accepted
- Date: 2026-12-23
- Context: Binary pass/fail crash reporting hides multi-factor system cascades (such as alternator loss causing pitot heat shed and icing-induced stall) and fails to quantify statistical landing scatter under crosswind gusts.
- Decision: Implement `wd-diagnostics` providing four engineering evaluators:
  1. `fault_tree`: Correlates fixed-step `RigidBodyState`, `SimTelemetry`, `AircraftSystemsState`, and `FailureState` streams into timestamped causal nodes (`FT_ELEC_DEPLETION`, `FT_ICING_DEGRADATION`, `FT_FUEL_STARVATION_RISK`, `FT_ROTOR_ENERGY_LOSS`, `FT_AERODYNAMIC_EXCEEDANCE`, `FT_BRAKE_OVERHEAT`) and remediation checklists.
  2. `monte_carlo`: Runs deterministic ChaCha8-seeded multi-trial approach/touchdown dispersion sweeps under perturbed crosswind/gust/turbulence fields, tracking P95 lateral drift and P95 touchdown sink rates against runway geometry.
  3. `stabilized_approach`: Audits 1,000 ft / 500 ft / 200 ft AGL energy gates and emits SVG glidepath traces.
  4. `structural_fatigue`: Accumulates Basquin/Palmgren-Miner damage across wing spars / rotor hubs, landing gear oleos, and propulsion drives.
- Consequences:
  - Positive: Post-flight engineering debriefs and acceptance negative controls verify statistical touchdown envelopes as well as deterministic single-flight runs.
  - Negative: Running high trial counts (`>32` trials) increases CLI/verifier CPU budget linearly.
