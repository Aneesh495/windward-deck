# ADR-012: Flight Dispatch Release Validation, Aerodynamic Polars, and Rotorcraft Performance Sweeps

- Status: Accepted
- Date: 2026-12-23
- Context: Flight planners and engineering users need repeatable pre-flight validation of Weight & Balance envelopes, density-altitude runway margins, ETP/PSR diversion planning, and clean aerodynamic/rotorcraft performance envelopes extracted directly from shipped aircraft models.
- Decision: Introduce two dedicated engineering crates without polluting core 120 Hz step execution:
  1. `wd-dynamics-bench`: Sweeps fixed-wing `Table2D` polars (`CL`, `CD`, `L/D`, excess power RoC), rotorcraft IGE/OGE hover ceilings and autorotation buckets, longitudinal/directional trim stability derivatives, and POH calibration checks, emitting standalone SVG polars.
  2. `wd-dispatch`: Solves constrained CG payload distribution (`auto_balance_payload`), audits factored 1.25x takeoff / 1.67x landing runway margins against `SceneryWorld` elevations, routes airway fuel + 45-min reserve requirements, computes Equal-Time Point / Point of Safe Return (`analyze_diversion_and_etp`), and formats standard ICAO `(FPL-...)` strings.
- Consequences:
  - Positive: Both `windward` CLI operators and `wd-verify` acceptance checks validate dispatch legality and aerodynamic calibration directly from authoritative model tables.
  - Negative: High-altitude cruise TAS approximations in pre-flight dispatch assume steady ISA+deviation density ratios along each leg rather than step-climb integration.
