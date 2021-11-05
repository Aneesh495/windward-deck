# ADR-010: Procedural ATC Phraseology, AI Pattern Traffic, and TCAS Advisories

- Status: Accepted
- Date: 2026-12-23
- Context: Simulated airport operations require grounded aviation communication phraseology, deterministic non-player traffic circuits around multi-runway fields, runway incursion detection, and closure-rate conflict resolution without external network APIs.
- Decision: Implement `wd-atc` as an isolated crate containing three cooperating modules:
  1. `phraseology`: Generates ICAO/FAA taxi, takeoff, landing, frequency handoff, and missed-approach clearances bound to real `AirportSpec` runway designators and CTAF/tower frequencies.
  2. `traffic`: Runs deterministic AI circuit actors along upwind, crosswind, downwind, base, and final legs with runway occupancy intersection guards (`RunwayIncursionAlert`).
  3. `tcas`: Computes horizontal Tau, vertical closure rate, Traffic Advisories (TA), and climb/descend Resolution Advisories (RA) consumed by `wd-audio` cockpit chimes and `wd-render-gpu` traffic silhouettes.
- Consequences:
  - Positive: Offline deterministic replay compatibility is preserved while delivering traffic conflict alerts and airport pattern situational awareness.
  - Negative: Voice synthesis remains text plus synthesized acoustic chimes rather than continuous neural text-to-speech.
