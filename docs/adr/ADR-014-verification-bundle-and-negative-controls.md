# ADR-014: Independent Offline Acceptance Verification and Semantic Negative Controls

- Status: Accepted
- Date: 2026-12-23
- Context: Self-reported test booleans and ordinary file checksums can be bypassed if an agent mutates physics tolerances, truncates replay inputs, or falsifies asset licenses and simply recomputes `SHA256SUMS.txt`.
- Decision: Separate evidence emission (`wd-verify::acceptance`) from independent verification (`wd-verify::verifier`) and test both against eight semantic negative controls (`wd-verify::neg_controls`):
  - `verifier` validates `SHA256SUMS.txt` byte digests, enforces domain breadth counts (G01), numerical invariants and JSBSim differential tolerances (G02), 36 mission completeness invariants (G03), runway elevation/seam errors and >150 km corridor continuity (G04), hardware benchmark thresholds (G05), non-blank PNG / valid WAV binary headers, canonical replay re-simulation at `1/120 s` (G06), and engineering polar/dispersion P95 limits.
  - `neg_controls` mutates each invariant (`NC01`..`NC08`), recomputes internal/file SHA-256 digests legitimately, and asserts that `verify_acceptance_bundle` rejects all eight tampered bundles.
- Consequences:
  - Positive: Any regression in physics, trajectory replay determinism, dispersion scatter, or license provenance fails offline verification immediately even with valid file hashes.
  - Negative: Acceptance bundle generation and full replay re-simulation require ~5-8 seconds on release hardware.
