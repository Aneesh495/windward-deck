# ADR-005: Pitot-Static Instrument Lag, Accessibility Palette, and Auto-Verified Checklists

- Status: Accepted
- Date: 2026-12-22
- Context: Flight training depends on readable cockpit gauges across desktop resolutions and accessibility needs, plus checklists that verify real aircraft state rather than acting as static checkboxes.
- Decision: Separate `wd-cockpit` from `wd-sim` so `CockpitInstruments` applies realistic pitot-static IAS/VSI lag, Kollsman barometric altimeter offsets, and regional magnetic variation without mutating physics truth. Provide `AccessibilitySettings` (high-contrast gauge styling, 0.85x to 1.75x HUD font scale, colorblind-safe PAPI text/shape labels, and callout annotations). Drive `ChecklistState` directly from live `RigidBodyState` and `SimTelemetry` while allowing explicit manual overrides where appropriate.
- Consequences:
  - Positive: Both the GPU HUD and CPU software reference renderer share identical instrument numbers, annunciators, and accessibility labels.
  - Negative: Visual gauge styling updates must pass through `AccessibilitySettings` rather than hardcoding colors in shader or UI widgets.
