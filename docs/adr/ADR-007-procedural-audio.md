# ADR-007: Procedural Aviation Audio Synthesis for Deterministic Headless Verification

- Status: Accepted
- Date: 2026-12-22
- Context: Audio assets in flight simulators often rely on large proprietary soundbanks and OS audio drivers that fail or vary across headless CI runners.
- Decision: Implement `wd-audio::ProceduralAudioEngine` as a deterministic 22.05 kHz multi-harmonic synthesizer keyed to `EngineKind`, live `engine_power_pct`, `rotor_rpm_pct`, airspeed wind noise, stall/overspeed warning tones, and VRS buffet modulation. Export standard PCM WAV files on demand without requiring live audio hardware output devices during headless tests or verification.
- Consequences:
  - Positive: Zero third-party sample licensing risks, compact disk footprint, and bit-deterministic audio telemetry in CI.
  - Negative: Engine sound character is synthetic rather than studio-recorded piston or turbine recordings.
