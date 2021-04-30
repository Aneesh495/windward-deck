# ADR-001: Fixed 120 Hz Simulation Tick Decoupled from Render and Streaming Loops

- Status: Accepted
- Date: 2026-12-22
- Context: Desktop flight simulation mixes stiff spring-damper ground contact, blade-element rotorcraft torque dynamics, variable GPU frame pacing, and asynchronous scenery tile streaming. Coupling physics integration step size to frame delta introduces energy drift, strut oscillation, and non-deterministic replays.
- Decision: Run all rigid-body integration, aerodynamic force evaluation, ground contact, fuel/electrical state, and autopilot/replay input consumption at a strict fixed step `FIXED_SIM_DT = 1.0 / 120.0` seconds using 4th-order Runge-Kutta (RK4) integration in `wd-sim`. Time acceleration (`1x`, `2x`, `4x`) executes exact integer multiples of the fixed 120 Hz sub-step rather than scaling `dt`. Camera interpolation, GPU rendering, and scenery tile streaming run independently and consume immutable telemetry/state snapshots.
- Consequences:
  - Positive: Bit-deterministic flight replays, zero time-acceleration integration drift, stable ground contact across all six aircraft weights (440 kg sailplane to 37,500 kg regional jet).
  - Negative: At `4x` time acceleration on slow CPUs, simulation consumes up to 480 fixed steps per wall second; bounded frame step budgets cap spiral-of-death accumulation if wall frame time spikes.
