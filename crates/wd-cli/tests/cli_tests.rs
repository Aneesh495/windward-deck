use clap::Parser;
use wd_cli::{dispatch, WindwardCli};

#[test]
fn cli_dispatches_all_core_and_operator_subcommands() {
    let base = std::env::temp_dir().join("wd_cli_tests");
    let _ = std::fs::remove_dir_all(&base);
    std::fs::create_dir_all(&base).unwrap();

    let fly_csv = base.join("fly.csv");
    let map_png = base.join("map.png");
    let acmi_out = base.join("flight.acmi");
    let gdl_out = base.join("flight.gdl90");
    let cmds = [
        vec!["windward", "fly", "--duration", "4", "--csv", fly_csv.to_str().unwrap()],
        vec!["windward", "mission", "--list"],
        vec!["windward", "wb-perf", "--aircraft", "wd208_caravaner", "--airport", "KASE"],
        vec!["windward", "jsbsim-compare"],
        vec!["windward", "map", "--dep", "KPAE", "--dst", "KSQL", "--out", map_png.to_str().unwrap()],
        vec!["windward", "scenery", "--icao", "KASE"],
        vec!["windward", "nav", "--dep", "KPAE", "--dst", "KASE"],
        vec!["windward", "metar", "--icao", "KASE"],
        vec!["windward", "atc", "--icao", "KPAE"],
        vec!["windward", "calibrate", "--preset", "heli"],
        vec!["windward", "provenance"],
        vec!["windward", "hardware-profile"],
        vec!["windward", "brief", "--aircraft", "wd208_caravaner", "--dep", "KPAE", "--dst", "KASE"],
        vec!["windward", "export-acmi", "--duration", "3", "--out-acmi", acmi_out.to_str().unwrap(), "--out-gdl90", gdl_out.to_str().unwrap()],
        vec!["windward", "drill"],
        vec!["windward", "logbook"],
        vec!["windward", "procedures", "--icao", "KASE"],
        vec!["windward", "dispatch", "--aircraft", "wd750_meridian", "--dep", "KPAE", "--dst", "PAJN"],
        vec!["windward", "polars", "--aircraft", "wd172_skycrest"],
        vec!["windward", "dispersion", "--aircraft", "wd172_skycrest", "--airport", "KPAE", "--trials", "4"],
        vec!["windward", "audit-telemetry", "--aircraft", "wd22_sparrowhawk", "--airport", "CO88", "--inject-failure", "governor"],
    ];

    for argv in cmds {
        let cli = WindwardCli::try_parse_from(&argv).expect("CLI parse failed");
        dispatch(cli).unwrap_or_else(|e| panic!("command {:?} failed: {}", argv, e));
    }

    assert!(base.join("fly.csv").exists());
    assert!(base.join("map.png").exists());
    let _ = std::fs::remove_dir_all(&base);
}
