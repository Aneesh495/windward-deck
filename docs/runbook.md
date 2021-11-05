# Operator Runbook

This runbook documents standard build, test, acceptance verification, diagnostic inspection, desktop launch, and release staging procedures for Windward Deck.

## Prerequisites
- Rust toolchain `>= 1.88.0` with `cargo`
- Python 3 (`>= 3.9`)
- Graphviz (`dot`) for regenerating `.svg`/`.png` architecture diagrams
- Metal (macOS) or Vulkan (Linux/Windows) drivers for `wd-render-gpu` and interactive `windward-desktop`

## Standard Make Targets
- `make bootstrap`: Checks `rustc --version`, compiles workspace release binaries (`windward`, `windward-desktop`), and runs `windward bootstrap`.
- `make test`: Runs `cargo test --workspace --release` across all workspace unit and integration suites.
- `make lint-docs`: Executes `python3 scripts/lint_docs.py` verifying zero em/en/double-hyphen prose dashes across Markdown docs.
- `make diagrams`: Renders every `docs/diagrams/*.dot` graph into `.svg` and `.png`.
- `make demo`: Runs `windward demo --out-dir evidence/demo` producing Demo 1 (fixed-wing parking-stand crosswind takeoff/landing at `KPAE`) and Demo 2 (helicopter hover & climb at `CO88`) artifacts.
- `make acceptance`: Emits the complete G01-G06 acceptance evidence bundle to `evidence/acceptance`.
- `make verify`: Runs offline independent bundle verification and all 8 semantic negative controls against `evidence/acceptance`.
- `make release`: Stages verified binaries, checksums, and release notes for version tagging (`TAG=v0.1.0` default).

## Operator CLI Workflows (`windward`)
- **Launch interactive 3D simulator**: `cargo run --release -p wd-app` (supports `--aircraft`, `--airport`, `--mission`, `--weather`, `--tod`, `--high-contrast`).
- **Pre-flight dispatch & ETP check**:
  `cargo run --release -p wd-cli -- dispatch --aircraft wd750_meridian --dep KPAE --dst PAJN --alt-ft 28000 --payload-kg 2400`
- **Aerodynamic polar, rotor ceiling & POH calibration**:
  `cargo run --release -p wd-cli -- polars --aircraft wd172_skycrest --svg-out evidence/polar.svg`
- **Seeded crosswind Monte-Carlo dispersion sweep**:
  `cargo run --release -p wd-cli -- dispersion --aircraft wd172_skycrest --airport KPAE --trials 12 --crosswind-kt 12 --gust-kt 5`
- **Fault-tree and structural fatigue audit**:
  `cargo run --release -p wd-cli -- audit-telemetry --aircraft wd22_sparrowhawk --airport CO88 --inject-failure governor`
- **Mission execution & replay**:
  `cargo run --release -p wd-cli -- mission --id L06_rotor_hover_basics`

## Failure Triage
- If `windward verify` reports a checksum or replay mismatch, do not manually regenerate `SHA256SUMS.txt` over edited outputs; regenerate from a clean `make acceptance` run and inspect git diff/fixture seeds.
- If a headless CI node has no hardware GPU adapter (`NoGpuAdapter`), `wd-render-gpu` reports `available=false` cleanly while `wd-render-soft` provides full CPU reference frames and `wd-verify` skips hardware GPU PNG checks unless `available=true`.
