use std::process::Command;

#[test]
fn unknown_aircraft_is_rejected_before_launch() {
    let output = Command::new(env!("CARGO_BIN_EXE_windward-desktop"))
        .args(["--aircraft", "definitely-not-an-aircraft", "--max-frames", "1"])
        .output()
        .expect("run windward-desktop");
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("unknown aircraft id 'definitely-not-an-aircraft'"),
        "{stderr}"
    );
}
