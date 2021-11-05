# Data Contracts and Persistence Formats

Windward Deck enforces explicit schema versions and canonical JSON/CSV/binary framing across persistence, replay, navigation, and verification artifacts.

## 1. Aircraft Specification (`wd-aircraft::AircraftSpec`)
- **Format**: JSON (`schema_version.major == 1`) with `id`, `family`, `MassInertiaSpec`, `PropulsionSpec`, optional `RotorSpec`, `AeroTables` (`Table1D` / `Table2D`), `GearSpec`, `FuelSpec`, `CockpitLimits`, and `ProvenanceRecord`.
- **Canonical Seal**: `compute_canonical_sha256()` digests normalized structural definitions at catalog initialization.

## 2. Simulation Snapshot (`wd-sim::SimSnapshot`)
- **Contents**: `aircraft_id`, `profile`, `RigidBodyState`, `WindField`, `AtmosphereState`, `AircraftSystemsState`, `FailureState`, `state_sha256`.
- **Float Quantization**: `SimSnapshot::compute_hash` multiplies finite scalars by `1e7` and rounds to `i64` before UTF-8 canonical serialization and SHA-256 digestion, eliminating cross-platform float text formatting drift.

## 3. Private Local Replay (`wd-controls::FlightReplay`)
- **Privacy Flag**: `private_local_only: true`; replays remain strictly local unless explicitly exported by the operator.
- **Contents**: `schema_version`, `aircraft_id`, `airport_icao`, `initial_snapshot`, RLE compressed `Vec<ReplayFrameDelta>`, `keyframes: Vec<(u64, SimSnapshot)>` for rapid seek via `seek_to_tick`, `total_ticks`, `final_state_sha256`, and `recording_sha256`.

## 4. Mission Checkpoint (`wd-missions::MissionCheckpoint`)
- **Contents**: `schema_version`, `mission_id`, `seed`, `Elapsed` progress state, active waypoint index, embedded `SimSnapshot`, and `checkpoint_sha256` for deterministic suspend/resume equivalence.

## 5. Pilot Logbook Hash Chain (`wd-logbook::PilotLogbook`)
- **Integrity Chain**: Every `LogbookEntry` stores `prev_entry_sha256` linking sequentially from genesis (`"GENESIS"`) plus `entry_sha256` computed over flight hours, aircraft, airports, landings, and PIC totals. `PilotLogbook::verify_chain()` rejects any retroactive alteration.

## 6. Acceptance Bundle Manifest (`SHA256SUMS.txt` + `acceptance_report.json` + `engineering_report.json`)
- Standard GNU `sha256sum` format (`<64-hex>  <filename>`) covering every JSON, CSV, PNG, WAV, SVG, and Markdown summary emitted by `windward acceptance` and `wd-verify`.

## 7. Telemetry Exports (`wd-telemetry`)
- **FDR CSV**: Fixed columns (`sim_time_s,lat_deg,lon_deg,alt_msl_ft,alt_agl_ft,ias_kt,tas_kt,gs_kt,vsi_fpm,pitch_deg,roll_deg,heading_deg,load_factor_g,fuel_kg,on_ground`).
- **Tacview ACMI 2.2**: UTF-8 `FileType=text/acmi/tacview` with `#<time>` frames and geodetic object updates.
- **GDL90**: Asynchronous HDLC `0x7E` flag-framed binary messages with CCITT CRC-16 FCS (`0x1021`) and `0x7D` byte stuffing.
