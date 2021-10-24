//! Unified `windward` operator CLI parsing and dispatch.

pub mod cmd_brief;
pub mod cmd_engineering;
pub mod cmd_export_and_sim;
pub mod cmd_flight;
pub mod cmd_lifecycle;
pub mod cmd_world;

use clap::{Parser, Subcommand};
use std::path::PathBuf;

#[derive(Parser, Debug)]
#[command(
    name = "windward",
    version,
    about = "Windward Deck civilian fixed-wing and rotorcraft 3D flight simulator CLI"
)]
pub struct WindwardCli {
    #[command(subcommand)]
    pub command: WindwardCommand,
}

#[derive(Subcommand, Debug)]
pub enum WindwardCommand {
    /// Bootstrap toolchain and check workspace build readiness
    Bootstrap,
    /// Run required fixed-wing parking-stand crosswind & helicopter hover demonstrations
    Demo {
        #[arg(long = "out-dir", alias = "out", default_value = "evidence/demo")]
        out: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Execute workspace or package release test suite
    Test {
        #[arg(long)]
        package: Option<String>,
    },
    /// Generate full G01-G06 acceptance evidence bundle (PNGs, WAVs, replays, provenance, SHA256SUMS)
    Acceptance {
        #[arg(long = "out-dir", alias = "out")]
        out: Option<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// Independently recompute and verify an emitted acceptance bundle (and run semantic negative controls)
    Verify {
        #[arg(long)]
        bundle: Option<PathBuf>,
        #[arg(long, default_value_t = true)]
        with_neg_controls: bool,
        #[arg(long)]
        out: Option<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// Run the 6 semantic negative controls against an acceptance bundle
    NegControls {
        #[arg(long)]
        bundle: Option<PathBuf>,
        #[arg(long)]
        out: Option<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// Stage release evidence, verified checksums, and release notes for a version tag
    Release {
        #[arg(long, default_value = "v0.1.0")]
        tag: String,
        #[arg(long = "out-dir", alias = "out")]
        out: Option<PathBuf>,
    },
    /// Run a headless flight simulation segment and print or export CSV telemetry
    Fly {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long, default_value = "KPAE")]
        airport: String,
        #[arg(long, default_value_t = 12.0)]
        duration: f64,
        #[arg(long, default_value_t = 0.88)]
        throttle: f64,
        #[arg(long, default_value = "clear")]
        weather: String,
        #[arg(long)]
        csv: Option<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// List or run authored school lessons and campaign missions
    Mission {
        #[arg(long)]
        id: Option<String>,
        #[arg(long)]
        list: bool,
        #[arg(long)]
        json: bool,
    },
    /// Verify deterministic 120 Hz replay file or seek to a specific tick
    Replay {
        #[arg(long)]
        file: PathBuf,
        #[arg(long)]
        seek_tick: Option<u64>,
        #[arg(long)]
        json: bool,
    },
    /// Compute Weight & Balance CG envelope and Density Altitude Performance Card
    WbPerf {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long, default_value = "KASE")]
        airport: String,
        #[arg(long, default_value_t = 10.0)]
        temp_offset_c: f64,
        #[arg(long, default_value_t = 8.0)]
        headwind_kt: f64,
        #[arg(long)]
        json: bool,
    },
    /// Compare steady turns, cruise, and glide performance against JSBSim references
    JsbsimCompare {
        #[arg(long, default_value_t = true)]
        with_trim: bool,
        #[arg(long)]
        json: bool,
    },
    /// Render offline hypsometric + TAWS sectional chart PNG
    Map {
        #[arg(long, default_value = "KPAE")]
        dep: String,
        #[arg(long)]
        dst: Option<String>,
        #[arg(long, default_value = "artifacts/chart.png")]
        out: PathBuf,
        #[arg(long, default_value_t = 512)]
        width: u32,
        #[arg(long, default_value_t = 512)]
        height: u32,
    },
    /// Inspect regional scenery, runway elevations, props, and tile streaming continuity
    Scenery {
        #[arg(long)]
        icao: Option<String>,
        #[arg(long)]
        json: bool,
    },
    /// Plan multi-region airway route, ETE, reserve fuel, and approach procedures
    Nav {
        #[arg(long, default_value = "KPAE")]
        dep: String,
        #[arg(long, default_value = "KSQL")]
        dst: String,
        #[arg(long, default_value = "wd208_caravaner")]
        aircraft: String,
        #[arg(long, default_value_t = 11000.0)]
        alt_ft: f64,
        #[arg(long)]
        json: bool,
    },
    /// Format and verify station METAR and optional ATIS phonetic broadcast
    Metar {
        #[arg(long, default_value = "KASE")]
        icao: String,
        #[arg(long, default_value = "crosswind_gusts")]
        weather: String,
        #[arg(long, default_value_t = true)]
        atis: bool,
    },
    /// Simulate ATC clearances, pattern traffic, and TCAS advisories for an airport
    Atc {
        #[arg(long, default_value = "KPAE")]
        icao: String,
        #[arg(long, default_value = "N172WD")]
        callsign: String,
        #[arg(long, default_value = "KSQL")]
        dest: String,
    },
    /// Validate HOTAS / gamepad calibration presets and curve monotonicity
    Calibrate {
        #[arg(long, default_value = "t16000")]
        preset: String,
    },
    /// Audit and display shipped asset provenance manifest and SHA-256 checksums
    Provenance {
        #[arg(long)]
        json: bool,
    },
    /// Print published Minimum and Preferred hardware configuration requirements
    HardwareProfile {
        #[arg(long)]
        json: bool,
    },
    /// Generate combined POH, W&B, performance, airway, taxi, METAR, and ATIS dispatch brief
    Brief {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long, default_value = "KPAE")]
        dep: String,
        #[arg(long, default_value = "KSQL")]
        dst: String,
        #[arg(long, default_value_t = 9000.0)]
        alt_ft: f64,
        #[arg(long, default_value = "scattered_clouds")]
        weather: String,
        #[arg(long)]
        json: bool,
    },
    /// Export flight simulation run to Tacview ACMI 2.2, CSV FDR, and GDL90 binary stream
    ExportAcmi {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long, default_value = "KPAE")]
        airport: String,
        #[arg(long, default_value_t = 6.0)]
        duration: f64,
        #[arg(long)]
        out_acmi: PathBuf,
        #[arg(long)]
        out_csv: Option<PathBuf>,
        #[arg(long)]
        out_gdl90: Option<PathBuf>,
    },
    /// Execute scripted emergency drills (engine-out, autorotation, microburst escape, pitot blockage)
    Drill {
        #[arg(long)]
        name: Option<String>,
        #[arg(long)]
        json: bool,
    },
    /// Audit hash-chained pilot logbook, Part 61 currency, and flight school syllabus
    Logbook {
        #[arg(long, default_value_t = true)]
        sample_run: bool,
        #[arg(long)]
        json: bool,
    },
    /// List published SID, STAR, Missed Approach procedures and 25-NM Quadrant MSAs
    Procedures {
        #[arg(long, default_value = "KASE")]
        icao: String,
        #[arg(long)]
        json: bool,
    },
    /// Generate Part 135/GA flight dispatch release, CG load balance, ETP/PSR & ICAO FPL
    Dispatch {
        #[arg(long, default_value = "wd750_meridian")]
        aircraft: String,
        #[arg(long, default_value = "KPAE")]
        dep: String,
        #[arg(long, default_value = "PAJN")]
        dst: String,
        #[arg(long, default_value_t = 28_000.0)]
        alt_ft: f64,
        #[arg(long, default_value_t = 2400.0)]
        payload_kg: f64,
        #[arg(long, default_value_t = 0.90)]
        fuel_frac: f64,
        #[arg(long, default_value = "scattered_clouds")]
        weather: String,
        #[arg(long, default_value = "N750WD")]
        callsign: String,
        #[arg(long)]
        json: bool,
    },
    /// Extract aerodynamic CL/CD polar, excess power RoC curve, stability & POH checks
    Polars {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long)]
        mass_kg: Option<f64>,
        #[arg(long)]
        svg_out: Option<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// Run seeded ChaCha8 Monte-Carlo crosswind approach touchdown dispersion sweep
    Dispersion {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long, default_value = "KPAE")]
        airport: String,
        #[arg(long, default_value_t = 8)]
        trials: usize,
        #[arg(long, default_value_t = 10.0)]
        crosswind_kt: f64,
        #[arg(long, default_value_t = 4.5)]
        gust_kt: f64,
        #[arg(long, default_value_t = 49501)]
        seed: u64,
        #[arg(long)]
        json: bool,
    },
    /// Run telemetry fault-tree causal audit and Palmgren-Miner structural fatigue analysis
    AuditTelemetry {
        #[arg(long, default_value = "wd172_skycrest")]
        aircraft: String,
        #[arg(long, default_value = "KPAE")]
        airport: String,
        #[arg(long, default_value_t = 4.0)]
        duration: f64,
        #[arg(long)]
        inject_failure: Option<String>,
        #[arg(long)]
        json: bool,
    },
}

pub fn dispatch(cli: WindwardCli) -> Result<(), String> {
    match cli.command {
        WindwardCommand::Bootstrap => cmd_lifecycle::handle_bootstrap(),
        WindwardCommand::Demo { out, json } => cmd_lifecycle::handle_demo(&out, json),
        WindwardCommand::Test { package } => cmd_lifecycle::handle_test(package.as_deref()),
        WindwardCommand::Acceptance { out, json } => {
            cmd_lifecycle::handle_acceptance(out.as_deref(), json)
        }
        WindwardCommand::Verify {
            bundle,
            with_neg_controls,
            out,
            json,
        } => cmd_lifecycle::handle_verify(bundle.as_deref(), with_neg_controls, out.as_deref(), json),
        WindwardCommand::NegControls { bundle, out, json } => {
            cmd_lifecycle::handle_neg_controls(bundle.as_deref(), out.as_deref(), json)
        }
        WindwardCommand::Release { tag, out } => cmd_lifecycle::handle_release(&tag, out.as_deref()),
        WindwardCommand::Fly {
            aircraft,
            airport,
            duration,
            throttle,
            weather,
            csv,
            json,
        } => cmd_flight::handle_fly(
            &aircraft,
            &airport,
            duration,
            throttle,
            &weather,
            json,
            csv.as_deref(),
        ),
        WindwardCommand::Mission { id, list, json } => {
            cmd_flight::handle_mission(id.as_deref(), list, json)
        }
        WindwardCommand::Replay {
            file,
            seek_tick,
            json,
        } => cmd_flight::handle_replay(&file, seek_tick, json),
        WindwardCommand::WbPerf {
            aircraft,
            airport,
            temp_offset_c,
            headwind_kt,
            json,
        } => cmd_flight::handle_wb_perf(&aircraft, &airport, temp_offset_c, headwind_kt, json),
        WindwardCommand::JsbsimCompare { with_trim, json } => {
            cmd_flight::handle_jsbsim_compare(with_trim, json)
        }
        WindwardCommand::Map {
            dep,
            dst,
            out,
            width,
            height,
        } => cmd_world::handle_map(&dep, dst.as_deref(), &out, width, height),
        WindwardCommand::Scenery { icao, json } => cmd_world::handle_scenery(icao.as_deref(), json),
        WindwardCommand::Nav {
            dep,
            dst,
            aircraft,
            alt_ft,
            json,
        } => cmd_world::handle_nav(&dep, &dst, &aircraft, alt_ft, json),
        WindwardCommand::Metar {
            icao,
            weather,
            atis,
        } => cmd_world::handle_metar(&icao, &weather, atis),
        WindwardCommand::Atc {
            icao,
            callsign,
            dest,
        } => cmd_world::handle_atc(&icao, &callsign, &dest),
        WindwardCommand::Calibrate { preset } => cmd_world::handle_calibrate(&preset),
        WindwardCommand::Provenance { json } => cmd_world::handle_provenance(json),
        WindwardCommand::HardwareProfile { json } => cmd_world::handle_hardware_profile(json),
        WindwardCommand::Brief {
            aircraft,
            dep,
            dst,
            alt_ft,
            weather,
            json,
        } => cmd_brief::handle_preflight_brief(&aircraft, &dep, &dst, alt_ft, &weather, json),
        WindwardCommand::ExportAcmi {
            aircraft,
            airport,
            duration,
            out_acmi,
            out_csv,
            out_gdl90,
        } => cmd_export_and_sim::handle_export_acmi(
            &aircraft,
            &airport,
            duration,
            &out_acmi,
            out_csv.as_deref(),
            out_gdl90.as_deref(),
        ),
        WindwardCommand::Drill { name, json } => cmd_export_and_sim::handle_drill(name.as_deref(), json),
        WindwardCommand::Logbook { sample_run, json } => {
            cmd_export_and_sim::handle_logbook_and_curriculum(sample_run, json)
        }
        WindwardCommand::Procedures { icao, json } => cmd_export_and_sim::handle_procedures(&icao, json),
        WindwardCommand::Dispatch {
            aircraft,
            dep,
            dst,
            alt_ft,
            payload_kg,
            fuel_frac,
            weather,
            callsign,
            json,
        } => cmd_engineering::handle_dispatch(
            &aircraft,
            &dep,
            &dst,
            alt_ft,
            payload_kg,
            fuel_frac,
            &weather,
            &callsign,
            json,
        ),
        WindwardCommand::Polars {
            aircraft,
            mass_kg,
            svg_out,
            json,
        } => cmd_engineering::handle_polars(&aircraft, mass_kg, svg_out.as_deref(), json),
        WindwardCommand::Dispersion {
            aircraft,
            airport,
            trials,
            crosswind_kt,
            gust_kt,
            seed,
            json,
        } => cmd_engineering::handle_dispersion(&aircraft, &airport, trials, crosswind_kt, gust_kt, seed, json),
        WindwardCommand::AuditTelemetry {
            aircraft,
            airport,
            duration,
            inject_failure,
            json,
        } => cmd_engineering::handle_audit_telemetry(&aircraft, &airport, duration, inject_failure.as_deref(), json),
    }
}
