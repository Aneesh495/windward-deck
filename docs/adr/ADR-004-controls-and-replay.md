# ADR-004: Controller Disconnect Safe-Hold and Bit-Deterministic RLE Replay

- Status: Accepted
- Date: 2026-12-22
- Context: Hardware HOTAS sticks, rudder pedals, and gamepads can disconnect mid-flight or emit non-finite axis noise. Separately, flight lessons and verification gates require private local flight replays that reproduce the exact trajectory without storing bloated per-tick full state snapshots.
- Decision: Gate all controller input through `ControllerHealthMonitor::apply_or_safe_hold`. On device loss or non-finite axis readings, transition to `DisconnectedSafeHold` or `InvalidSignalHold`, center flight control axes (`aileron`, `elevator`, `rudder` = 0.0), and preserve last known `throttle` and `collective` while surfacing a cockpit `CTRL HOLD` annunciator. Record replays in `FlightRecorder` using an initial `SimSnapshot`, run-length-encoded `ControlInputs` per 120 Hz tick, 2-second keyframe snapshots, and SHA-256 verification of both the recording payload and the replayed final state.
- Consequences:
  - Positive: Controller unplugs never send sudden full-deflection roll commands, and 10-minute flights compress to tens of kilobytes while replaying bit-identically.
  - Negative: Replays remain coupled to exact `wd-sim` and `wd-aircraft` spec hashes; schema changes reject stale replays explicitly instead of silently diverging.
