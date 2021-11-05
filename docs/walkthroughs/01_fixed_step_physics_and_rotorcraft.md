# Walkthrough 01: Fixed-Timestep 6-DOF Flight Physics and Rotorcraft Dynamics

Windward Deck advances rigid-body aircraft state at a deterministic fixed step `FIXED_SIM_DT = 1.0 / 120.0` seconds (`crates/wd-sim/src/integrator.rs`). Both interactive desktop sessions (`SimulatorSession` in `crates/wd-app/src/session.rs`) and headless CLI/verification runners (`windward fly`, `wd-verify`) execute the same `FlightSimulator::step_fixed` integrator via accumulator sub-stepping (`TimeAccel::X1`, `X2`, `X4`).

## Control Flow

1. **Snapshot and Integrity**: `FlightSimulator` stores `RigidBodyState` (`pos_ned_m`, `vel_ned_mps`, `attitude`, `omega_body_rps`, fuel quantities, battery charge, spool state, prop/rotor azimuths). `SimSnapshot::compute_hash` quantizes floating-point values by `1e7` before SHA-256 digestion so JSON serialization roundtrips preserve bit-level snapshot verification.
2. **Forces and Moments (`fixed_wing.rs` and `rotorcraft.rs`)**:
   - Fixed-wing models evaluate tabulated `Table2D` lift and drag coefficients (`cl_alpha_flap`, `cd_alpha_flap`), `cm_alpha` pitching moment, dynamic rate damping (`cl_p`, `cm_q`, `cn_r`), compressibility wave drag (`mach_crit`), retractable gear and spoiler increments, and propeller thrust lapse.
   - Rotorcraft models (`wd22_sparrowhawk` piston 2-seat helicopter and `wd412_alpine` twin-turbine utility helicopter) compute blade-element disk thrust, ground-effect thrust boost near terrain, cyclic tip-path-plane flapping moments, tail rotor anti-torque authority, governor-coupled RPM inertia, and Vortex Ring State (`vrs_warning`) under steep low-airspeed descents.
3. **Ground Contact and Subsystems (`ground.rs`, `systems.rs`, `hazards.rs`)**:
   - Multi-wheel gear / skid spring-damper struts query `TerrainSurfaceQuery::sample_ned` to resolve terrain elevation, surface normal, prepared-surface friction vs turf/gravel/water drag, and crash limits (`HardLanding`, `TailOrWingStrike`, `GearUpGroundImpact`, `StructuralOverG`, `TerrainCollision`).
   - `AircraftSystemsState` tracks tank selector asymmetry, carb/airframe/pitot icing accretion, brake thermal fade above 320 C, hydraulic pressure, and cabin altitude.
   - `wd-sim::hazards` models Oseguera-Bowles microburst downbursts and Hallock-Burnham wake vortex encounters.
4. **Differential Validation (`jsbsim_ref.rs` and `wd-dynamics-bench`)**:
   - Analytical differential cases compare longitudinal steady glide, climb power, and turn load factor against reference equilibrium baselines within documented simplified-mode tolerances.
   - `wd-dynamics-bench` extracts clean and full-flap `L/D` polars (`extract_fixed_wing_polar`), excess-power climb curves, rotor hover ceilings (`sweep_rotorcraft_envelope`), and static stability derivatives (`evaluate_stability_and_trim_envelope`).
