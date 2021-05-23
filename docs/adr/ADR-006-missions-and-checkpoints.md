# ADR-006: Authored Flight School, Rotary-Wing Lessons, and Atomic Mission Checkpointing

- Status: Accepted
- Date: 2026-12-22
- Context: Acceptance gates G01 and G03 require at least 20 authored missions with real start/finish validation, three true rotary-wing lessons across two rotorcraft profiles, and evidence for interrupted/restore recovery.
- Decision: Author 24 missions in `wd-missions/src/catalog.rs` covering 8 flight school lessons (including `L06_rotor1_hover_pedal_turn`, `L07_rotor2_confined_mountain_pad`, and `L08_rotor3_autorotation_flare`) and 16 progression campaign missions across all 6 aircraft families and all 6 geographic regions. Validate every waypoint gate against `SceneryWorld::elevation_at` to prevent sub-terrain gates. Persist interrupted missions via `MissionCheckpoint` (containing `SimSnapshot`, gate index, hover hold accumulator, and SHA-256 integrity hash) using temp-file write and atomic rename.
- Consequences:
  - Positive: Every mission runs through `AutoFlightPilot` and human input identically, produces a deterministic `FlightReplay`, and recovers cleanly from mid-mission interruption.
  - Negative: Mission gate radii and sink-rate thresholds must stay calibrated when aircraft aerodynamics or terrain profiles are adjusted.
