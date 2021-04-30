# ADR-002: Fixed-Wing Aerodynamic Tables and BEMT Rotorcraft Model Boundaries

- Status: Accepted
- Date: 2026-12-22
- Context: Windward Deck must model distinct handling across trainer, turboprop, glider, regional jet, light rotorcraft, and utility rotorcraft families while remaining verifiable against documented reference curves such as JSBSim.
- Decision: Model fixed-wing aircraft with validated 2D `CL(alpha, flap)` and `CD(alpha, flap)` tables, 1D `Cm(alpha)` pitching moment, ground-effect lift/drag modulation, propwash tail effectiveness, and Mach drag-divergence rise. Model rotorcraft with Blade Element Momentum Theory (BEMT) Glauert iterative inflow, cyclic flapping stiffness, effective translational lift (ETL), Vortex Ring State (VRS) descent instability, and torque-coupled main rotor RPM conservation for true autorotation.
- Simplified Modes Explicitly Documented:
  - Propeller windmilling drag during unpowered trainer glide uses a fixed idle drag polar rather than dynamic blade-element windmilling.
  - Turbine spool dynamics use a first-order lag constant `spool_tau_s` rather than a multi-stage thermodynamic gas-path model.
  - Sailplane wing aerodynamics assume a rigid wing polar without aeroelastic wing-bend washout.
- Consequences: All aerodynamic tables reject unsorted or non-finite inputs on load (`wd-aircraft`), and the differential JSBSim comparison suite (`wd-sim/src/jsbsim_ref.rs`) continuously checks turn-rate, glide L/D, and stabilized 3-degree glideslope residuals.
