# Windward Deck

Windward Deck is a modular 3D civilian fixed-wing and rotorcraft flight simulator engineered in Rust around a deterministic `1/120 s` (`120 Hz`) RK4 rigid-body kernel, WGS84 geodesy, streamed heightfield scenery with independent world-origin rebasing, dual CPU software and hardware `wgpu` rendering pipelines, procedural DSP acoustics, 36 authored lessons and campaign sorties, dispatch/aerodynamic engineering benches, causal diagnostics, and cryptographic offline acceptance verification.

![System Architecture](docs/diagrams/01_system_architecture.png)

## Core Capabilities

- **Six Distinct Aircraft Families (`wd-aircraft`)**:
  - `wd172_skycrest`: Single-engine piston trainer
  - `wd208_caravaner`: Backcountry turboprop utility single
  - `wd24_albatross`: High-aspect 18 m sailplane with airbrakes
  - `wd750_meridian`: Twin-turbofan swept-wing regional jetliner
  - `wd22_sparrowhawk`: Light two-seat piston helicopter
  - `wd412_alpine`: Twin-turbine four-blade alpine utility helicopter
- **Deterministic 120 Hz Simulation Core (`wd-sim`)**:
  - Fixed `1/120 s` RK4 step decoupled from variable frame rates (`X1`, `X2`, `X4` accumulator stepping).
  - Multi-wheel and helicopter skid spring-damper ground reactions with asphalt, gravel, turf, and water surface semantics.
  - Subsystems (`systems.rs`): fuel tank selector asymmetry, carb/pitot/wing icing accretion, brake thermal fade above 320 C, hydraulic pressure, cabin altitude.
  - Environmental hazards (`hazards.rs`, `wd-weather`): Oseguera-Bowles microburst downbursts, Hallock-Burnham wake vortices, ridge/wave soaring lift, lee rotor turbulence, and Gaussian weather radar storm cells.
  - Analytical differential verification (`jsbsim_ref.rs`) comparing isolated steady glide, climb excess power, stall speed, and coordinated turn load factor against analytical baselines within explicit tolerances.
- **Nine Airports Across Six Regions (`wd-scenery`, `wd-nav`, `wd-atc`)**:
  - FAA NASR-compatible runways, helipads, taxi networks, PAPI/ALS/edge lighting, windsocks, rotating beacons, and coastal tide/barge states across `KPAE`, `WN42`, `KSQL`, `KASE`, `CO88`, `KACK`, `KSEZ`, `PAJN`, and `AK91`.
  - Continuous terrain tile streaming with `< 0.05 m` seam continuity, unloaded fallback queries, independent floating-origin rebasing (`RebaseFrame`), and `CorridorWorld` continuity exceeding 150 km.
  - Multi-region Victor/Jet airways solver (`AirwayNetwork`), SID/STAR/Missed approaches, AIM holding patterns, VNAV Top-of-Descent scheduler, RNP containment monitor, ATC phraseology, AI pattern traffic, and TCAS TA/RA advisories.
- **Dual Rendering & Procedural Audio (`wd-render-soft`, `wd-render-gpu`, `wd-audio`)**:
  - Pure-CPU deterministic Z-buffered reference rasterizer (`wd-render-soft`) with atmospheric cloud bands, rain streaks, rotor wash dust, and bitmap HUD/cockpit overlays.
  - Hardware `wgpu` 3D pipeline (`wd-render-gpu` Metal/Vulkan) featuring a `2048x2048` directional shadow map pass, atmospheric sky scattering dome, PCF shadow-sampled PBR-like world geometry, animated props/rotors/control surfaces, PAPI/ALS lighting, and 3D rain/dust/wingtip particles.
  - Native DSP wavetable & slipstream/rain/gear/flap synthesis (`ProceduralAudioEngine`, `AmbientCockpitDsp`) plus GPWS, TCAS, Low-Rotor horn, and VOR/ILS Morse ident callouts.
- **Controls, Replay Privacy, and Accessibility (`wd-controls`, `wd-cockpit`, `wd-missions`)**:
  - Controller calibration wizard, hardware presets, disconnect safe-hold, and private-local `FlightReplay` with canonical `1e7` float-quantized SHA-256 recording hashes and keyframe seeking.
  - Cockpit colorblind-safe palettes (`Deuteranopia`, `Protanopia`, `Tritanopia`), high-contrast HUD modes, reduced motion, and scalable typography.
  - 36 authored missions across PPL/Turbine/Glider/Jet/Rotorcraft training (`L01`-`L08` including true rotary lessons `L06`-`L08`) and operational campaign sorties (`C01`-`C16`, `M01`-`M12`) with interruptible checkpoint save/restore.
- **Flight Engineering, Dispatch, Diagnostics, and Offline Verification (`wd-dynamics-bench`, `wd-dispatch`, `wd-diagnostics`, `wd-verify`)**:
  - Aerodynamic polar extraction (`polar_*.svg`), rotorcraft IGE/OGE ceiling sweeps, and static longitudinal/directional stability sweeps.
  - Constrained CG payload distribution, factored runway length margins, ETP/PSR diversion planning, and ICAO `(FPL-...)` formatting.
  - Causal 6-domain system fault-tree analysis, ChaCha8-seeded Monte-Carlo crosswind touchdown dispersion sweeps, stabilized approach gates (`1000 / 500 / 200 ft` AGL), and Palmgren-Miner cumulative airframe fatigue tracking.
  - Offline verification (`wd-verify`) validating `SHA256SUMS.txt`, physical conservation/seam invariants, replay bit-exact re-simulation, polar/dispersion limits, and 8 semantic negative controls (`NC01`-`NC08`) where hashes are recomputed over mutated physics/provenance/replay/dispersion data.

## Quickstart

```bash
# 1. Verify toolchain and build workspace release targets
make bootstrap

# 2. Run the full workspace release test suite
make test

# 3. Generate Required Demo 1 (KPAE fixed-wing crosswind) & Demo 2 (CO88 rotor hover)
make demo

# 4. Generate G01-G06 acceptance evidence bundle & run independent verifier + 8 negative controls
make acceptance
make verify

# 5. Launch the interactive 3D desktop simulator
./target/release/windward-desktop --airport KPAE --aircraft wd172_skycrest
```

## Workspace Crate Map

- `crates/wd-math`: WGS84 geodesy, quaternions, ISA 1976 atmosphere, 1D/2D lookup tables, Dryden turbulence, origin rebase math
- `crates/wd-aircraft`: Fleet specs (6 families), CG/W&B evaluator, POH manuals, procedural 3D glTF/airframe mesh builders
- `crates/wd-sim`: 120 Hz RK4 integrator, fixed-wing & blade-element rotorcraft physics, gear contact, subsystems, hazards, JSBSim reference suite
- `crates/wd-scenery`: Airports, continuous DEM terrain, LRU tile streaming, offline charts, METARs, props, marine tides, >150 km corridor
- `crates/wd-controls`: Axis mapping, calibration wizard, disconnect monitor, 120 Hz RLE `FlightReplay` with keyframes
- `crates/wd-cockpit`: Pitot-static/AHRS instruments, flight director, CAS annunciators, MFD pages, forward TAWS/VSD radar, accessibility themes
- `crates/wd-missions`: 36 authored missions, `AutoFlightPilot`, checkpoint/restore state, debrief scoring
- `crates/wd-nav`: NAVAIDs, dual NAV/COM radio stack, airway Dijkstra router, SID/STAR/MSA procedures, holding entries, VNAV/RNP, FMS
- `crates/wd-atc`: ATC phraseology, AI pattern traffic, runway incursion monitor, TCAS TA/RA conflict resolution
- `crates/wd-weather`: Winds aloft grids, ridge/thermal soaring, mountain waves/rotors, SLD icing, RVR visibility, SIGMETs, radar cells
- `crates/wd-audio`: Procedural engine/rotor synthesis, touchdown chirp, ambient slipstream/actuator DSP, cockpit alert chimes, WAV export
- `crates/wd-render-soft`: Deterministic CPU software Z-buffer rasterizer, cloud/rain/dust passes, bitmap HUD
- `crates/wd-render-gpu`: Hardware `wgpu` Metal/Vulkan renderer with 2048x2048 shadows, sky dome, markings, particles, offscreen readback
- `crates/wd-dynamics-bench`: Fleet POH calibration, `CL`/`CD`/`L/D` polar SVG exporter, excess-power RoC, rotor H/V ceiling, modal stability sweep
- `crates/wd-dispatch`: Auto CG payload balance, Part 135/GA runway margin & fuel release validator, ETP/PSR diversion planner, ICAO FPL
- `crates/wd-diagnostics`: Causal fault-tree engine, Monte-Carlo crosswind dispersion campaign, stabilized approach auditor, structural fatigue counter
- `crates/wd-telemetry`: Black-box FDR CSV, Tacview ACMI 2.2, GDL90 CRC-16 framing, phase analyzer
- `crates/wd-logbook`: SHA-256 hash-chained pilot logbook, FAA Part 61 currency tracker, checkride examiner
- `crates/wd-training`: Structured flight school curriculum, CFI coaching, 4 scripted emergency drills, ACS maneuver grader
- `crates/wd-app`: Desktop application (`winit` + `wgpu` + `egui` + `gilrs`) and shared `SimulatorSession`
- `crates/wd-verify`: G01-G06 acceptance generator, offline verifier, asset provenance audit, 8 semantic negative controls, benchmarks
- `crates/wd-cli`: Unified `windward` operator CLI (`bootstrap`, `demo`, `acceptance`, `verify`, `neg-controls`, `fly`, `mission`, `dispatch`, `polars`, `dispersion`, `audit-telemetry`, `release`, etc.)

## Architecture Documentation

- **Architecture Decision Records (ADRs)**: [docs/adr/](docs/adr/) (`ADR-001` through `ADR-014`)
- **Architecture Diagrams**: [docs/diagrams/](docs/diagrams/) (`01_system_architecture` through `14_verification_and_release` in `.dot`, `.svg`, `.png`)
- **Source-Linked Walkthroughs**:
  - [01 Fixed-Timestep 6-DOF Physics and Rotorcraft](docs/walkthroughs/01_fixed_step_physics_and_rotorcraft.md)
  - [02 Scenery Streaming, Floating Rebase, and Corridors](docs/walkthroughs/02_scenery_streaming_and_rebase.md)
  - [03 Dual Rendering Pipelines, Procedural Audio, and Accessibility](docs/walkthroughs/03_rendering_audio_and_accessibility.md)
  - [04 Authored Missions, Replay Determinism, Diagnostics, and Verification](docs/walkthroughs/04_missions_replay_diagnostics_and_verification.md)
- **Operational Specs**:
  - [Data Contracts and Persistence Formats](docs/data_contracts.md)
  - [Operator Runbook](docs/runbook.md)
  - [Performance Benchmarks and Hardware Profiles](docs/performance_and_hardware.md)
  - [Known Limitations and Simplifications](docs/limitations.md)
