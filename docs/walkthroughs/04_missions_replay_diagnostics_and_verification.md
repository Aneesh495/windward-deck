# Walkthrough 04: Authored Missions, Replay Determinism, Diagnostics, and Offline Verification

Every flight training lesson, campaign sortie, dispatch release, and verification audit in Windward Deck runs deterministically against shared domain crates and canonical cryptographic checks.

## End-to-End Pipeline

1. **Authored Curriculum and Campaign (`crates/wd-missions/`)**:
   - `catalog.rs` and `campaign_ext.rs` define **36 authored missions** (`L01`-`L08`, `C01`-`C16`, `M01`-`M12`) spanning piston crosswind patterns, bush tailwheel landings, glider thermals, regional jet SID/ILS approaches, and true rotary-wing hovering, slope approaches, slung loads, and autorotation entries across `wd22_sparrowhawk` and `wd412_alpine`.
   - `AutoFlightPilot` (`pilot.rs`) flies fixed-wing and rotary missions autonomously during CI and acceptance gates, while `MissionCheckpoint` tests mid-flight interrupt save/restore equivalence.
2. **Private Local Replays and Keyframe Seeking (`crates/wd-controls/src/replay.rs`)**:
   - `FlightRecorder` captures RLE-compressed `ControlInputs` alongside periodic `SimSnapshot` keyframes and seals the trace using `compute_recording_sha256` (with canonical `1e7` float quantization). `verify_and_replay` re-simulates from `initial_snapshot` at `1/120 s` and requires bit-exact final state hash equality.
3. **Dispatch, Diagnostics, and Fatigue (`crates/wd-dispatch/`, `wd-diagnostics/`)**:
   - `wd-dispatch` computes CG load distributions, factored runway margins, ETP/PSR diversion alternates, and ICAO `(FPL-...)` flight plans.
   - `wd-diagnostics` evaluates causal system fault trees (`analyze_fault_tree`), seeded ChaCha8 Monte-Carlo crosswind dispersion campaigns (`run_crosswind_dispersion_campaign`), stabilized approach gates (`1000/500/200 ft` AGL), and Palmgren-Miner cumulative airframe fatigue.
4. **Independent Offline Verification and Negative Controls (`crates/wd-verify/`)**:
   - `generate_acceptance_bundle` produces the complete evidence directory (`acceptance_report.json`, `acceptance_summary.md`, `mission_matrix.csv`, `engineering_report.json`, `dispersion_campaign.json`, `polar_wd172.svg`, Demo 1 & Demo 2 trajectories/replays/PNGs/WAVs, `SHA256SUMS.txt`).
   - `verify_acceptance_bundle` independently validates hashes, physical thresholds, PNG/WAV payload structure, replay re-simulation, and dispersion scatter.
   - `run_negative_controls_suite` runs **8 semantic negative controls** (`NC01`..`NC08`), each mutating physics/trajectory/provenance/replay/dispersion/polar invariants and recomputing hashes legitimately to prove superficial checksum checks cannot fool the verifier.
