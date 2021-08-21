//! Project lifecycle CLI subcommands: bootstrap, demo, test, acceptance, verify, neg-controls, release.

use crate::cmd_flight::default_artifacts_dir;
use std::path::Path;
use std::process::Command;
use wd_missions::{run_demonstration_fixed_wing_crosswind, run_demonstration_helicopter_hover};
use wd_scenery::{get_airport_by_icao, SceneryWorld};
use wd_verify::{
    generate_acceptance_bundle, run_negative_controls_suite, verify_acceptance_bundle,
    write_sha256_manifest,
};

pub fn handle_bootstrap() -> Result<(), String> {
    println!("Bootstrapping Windward Deck toolchain and verifying local crates...");
    let status = Command::new("cargo")
        .args(["check", "--workspace"])
        .status()
        .map_err(|e| format!("failed to invoke cargo check: {}", e))?;
    if !status.success() {
        return Err("cargo check --workspace failed".into());
    }
    println!("Workspace build check passed. Ready for `windward demo`, `test`, `acceptance`, `verify`, `release`.");
    Ok(())
}

pub fn handle_demo(out_dir: &Path, json_out: bool) -> Result<(), String> {
    std::fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let (fw_out, fw_rep) =
        run_demonstration_fixed_wing_crosswind().map_err(|e| e.to_string())?;
    let kpae = SceneryWorld::for_airport(get_airport_by_icao("KPAE").map_err(|e| e.to_string())?);
    let fw_rep_check = fw_rep.verify_and_replay(&kpae).map_err(|e| e.to_string())?;

    let (rw_out, rw_rep) =
        run_demonstration_helicopter_hover().map_err(|e| e.to_string())?;
    let co88 = SceneryWorld::for_airport(get_airport_by_icao("CO88").map_err(|e| e.to_string())?);
    let rw_rep_check = rw_rep.verify_and_replay(&co88).map_err(|e| e.to_string())?;

    fw_rep
        .save_private_local(&out_dir.join("demo1_fixed_wing.replay.json"))
        .map_err(|e| e.to_string())?;
    rw_rep
        .save_private_local(&out_dir.join("demo2_helicopter_hover.replay.json"))
        .map_err(|e| e.to_string())?;

    if json_out {
        let obj = serde_json::json!({
            "demo1_fixed_wing_crosswind": { "outcome": fw_out, "replay_match": fw_rep_check.deterministic_match },
            "demo2_helicopter_hover": { "outcome": rw_out, "replay_match": rw_rep_check.deterministic_match },
        });
        println!("{}", serde_json::to_string_pretty(&obj).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Demo 1 (Parking stand -> Crosswind T/O -> Land KPAE): passed={} score={} gates={}/{} airborne={:.1}s sink={:.2}m/s replay_ok={}",
            fw_out.passed,
            fw_out.score,
            fw_out.gates_cleared,
            fw_out.total_gates,
            fw_out.airborne_duration_s,
            fw_out.max_touchdown_sink_mps,
            fw_rep_check.deterministic_match
        );
        println!(
            "Demo 2 (Alpine Helicopter Approach & Hover CO88): passed={} score={} hover={:.1}s airborne={:.1}s min_rrpm={:.1}% replay_ok={}",
            rw_out.passed,
            rw_out.score,
            rw_out.hover_hold_s,
            rw_out.airborne_duration_s,
            rw_out.min_rotor_rpm_pct,
            rw_rep_check.deterministic_match
        );
    }
    if !fw_out.passed || !rw_out.passed || !fw_rep_check.deterministic_match || !rw_rep_check.deterministic_match {
        return Err("one or more required demonstrations failed".into());
    }
    Ok(())
}

pub fn handle_test(package: Option<&str>) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.args(["test", "--release"]);
    if let Some(pkg) = package {
        cmd.args(["-p", pkg]);
    } else {
        cmd.arg("--workspace");
    }
    let st = cmd.status().map_err(|e| format!("failed to run cargo test: {}", e))?;
    if !st.success() {
        return Err("cargo test failed".into());
    }
    Ok(())
}

pub fn handle_acceptance(out_dir: Option<&Path>, json_out: bool) -> Result<(), String> {
    let target = out_dir
        .map(|p| p.to_path_buf())
        .unwrap_or_else(|| default_artifacts_dir().join("acceptance"));
    let bundle = generate_acceptance_bundle(&target)?;

    if json_out {
        println!("{}", serde_json::to_string_pretty(&bundle).map_err(|e| e.to_string())?);
    } else {
        println!("Windward Deck G01-G06 Acceptance Bundle -> {:?}", bundle.output_dir);
        for g in &bundle.report.gates {
            println!("  [{}] {:<6} {} -> {}", if g.passed { "PASS" } else { "FAIL" }, g.gate_id, g.title, g.summary);
        }
        println!(
            "Artifacts ({} files, SHA256SUMS written): {:?}",
            bundle.artifact_files.len(),
            bundle.sha256_manifest_path
        );
    }

    if !bundle.report.all_gates_passed {
        return Err("acceptance gates failed".into());
    }
    Ok(())
}

pub fn handle_verify(
    bundle_dir: Option<&Path>,
    run_neg: bool,
    out_json: Option<&Path>,
    json_out: bool,
) -> Result<(), String> {
    let dir = bundle_dir
        .map(|p| p.to_path_buf())
        .unwrap_or_else(|| default_artifacts_dir().join("acceptance"));
    let audit = verify_acceptance_bundle(&dir)?;

    let neg = if run_neg {
        let neg_dir = dir.join("_neg_controls_tmp");
        let rep = run_negative_controls_suite(&dir, &neg_dir)?;
        let _ = std::fs::remove_dir_all(&neg_dir);
        if !rep.all_rejected {
            return Err("one or more semantic negative controls were NOT rejected!".into());
        }
        Some(rep)
    } else {
        None
    };

    let obj = serde_json::json!({ "verification": audit, "negative_controls": neg });
    if let Some(p) = out_json {
        if let Some(par) = p.parent() {
            std::fs::create_dir_all(par).map_err(|e| e.to_string())?;
        }
        let body = serde_json::to_string_pretty(&obj).map_err(|e| e.to_string())?;
        std::fs::write(p, body).map_err(|e| e.to_string())?;
    }

    if json_out {
        println!("{}", serde_json::to_string_pretty(&obj).map_err(|e| e.to_string())?);
    } else {
        println!(
            "VERIFIED cleanly: {} files checked | Demo1={} ticks ({:.0}m span) | Demo2={} ticks ({:.1}s hover) | Provenance={} assets",
            audit.verified_files_count,
            audit.demo1_replay_ticks,
            audit.demo1_displacement_m,
            audit.demo2_replay_ticks,
            audit.demo2_hover_hold_s,
            audit.provenance_entries_verified
        );
        if let Some(nc) = &neg {
            println!("Semantic Negative Controls ({}/{} properly rejected):", nc.results.iter().filter(|r| r.rejected_as_expected).count(), nc.total_controls);
            for r in &nc.results {
                println!("  [REJECTED] {}: {}", r.control_id, r.rejection_reason);
            }
        }
    }
    Ok(())
}

pub fn handle_neg_controls(
    bundle_dir: Option<&Path>,
    out_json: Option<&Path>,
    json_out: bool,
) -> Result<(), String> {
    let dir = bundle_dir
        .map(|p| p.to_path_buf())
        .unwrap_or_else(|| default_artifacts_dir().join("acceptance"));
    if !dir.join("acceptance_report.json").exists() {
        let _ = generate_acceptance_bundle(&dir)?;
    }
    let neg_dir = dir.join("_neg_controls_tmp");
    let rep = run_negative_controls_suite(&dir, &neg_dir)?;
    let _ = std::fs::remove_dir_all(&neg_dir);

    if let Some(p) = out_json {
        if let Some(par) = p.parent() {
            std::fs::create_dir_all(par).map_err(|e| e.to_string())?;
        }
        let body = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        std::fs::write(p, body).map_err(|e| e.to_string())?;
    }

    if json_out {
        println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?);
    } else {
        for r in &rep.results {
            println!(
                "[{}] {} -> {}",
                if r.rejected_as_expected { "PASS_REJECT" } else { "FAIL_LEAK" },
                r.control_id,
                r.rejection_reason
            );
        }
    }
    if !rep.all_rejected {
        return Err("semantic negative controls failed".into());
    }
    Ok(())
}

pub fn handle_release(version_tag: &str, out_dir: Option<&Path>) -> Result<(), String> {
    let rel_dir = out_dir
        .map(|p| p.to_path_buf())
        .unwrap_or_else(|| default_artifacts_dir().join(format!("release-{}", version_tag)));
    let ev_dir = rel_dir.join("evidence");
    let bundle = generate_acceptance_bundle(&ev_dir)?;
    let audit = verify_acceptance_bundle(&ev_dir)?;
    if !audit.all_checks_passed {
        return Err("release aborted: bundle verification failed".into());
    }
    let neg_dir = rel_dir.join("_neg_tmp");
    let neg = run_negative_controls_suite(&ev_dir, &neg_dir)?;
    let _ = std::fs::remove_dir_all(&neg_dir);
    if !neg.all_rejected {
        return Err("release aborted: negative controls failed".into());
    }

    let neg_json = serde_json::to_string_pretty(&neg).map_err(|e| e.to_string())?;
    std::fs::write(rel_dir.join("negative_controls.json"), neg_json).map_err(|e| e.to_string())?;

    let release_notes = format!(
        "# Windward Deck {}\n\n- Gates G01-G06 Passed: {}\n- Verified Provenance Assets: {}\n- Semantic Negative Controls Rejected: {}/{}\n- Demo 1 (Crosswind Parking Stand -> KPAE): passed={}, score={}\n- Demo 2 (Alpine Helicopter Approach & Hover CO88): passed={}, hover={:.1}s\n- Hardware GPU Bench: {} ({} / {}), {:.2} ms avg\n- CPU Soft Bench: {:.2} ms avg @ {}x{}\n",
        version_tag,
        bundle.report.all_gates_passed,
        audit.provenance_entries_verified,
        neg.total_controls,
        neg.total_controls,
        bundle.report.demo1_fixed_wing_outcome.passed,
        bundle.report.demo1_fixed_wing_outcome.score,
        bundle.report.demo2_rotorcraft_outcome.passed,
        bundle.report.demo2_rotorcraft_outcome.hover_hold_s,
        bundle.report.g05_benchmarks.hardware_gpu_render.adapter_name,
        bundle.report.g05_benchmarks.hardware_gpu_render.backend,
        bundle.report.g05_benchmarks.hardware_gpu_render.device_type,
        bundle.report.g05_benchmarks.hardware_gpu_render.mean_frame_ms,
        bundle.report.g05_benchmarks.cpu_soft_render.mean_frame_ms,
        bundle.report.g05_benchmarks.cpu_soft_render.width,
        bundle.report.g05_benchmarks.cpu_soft_render.height,
    );
    std::fs::write(rel_dir.join("RELEASE_EVIDENCE.md"), release_notes).map_err(|e| e.to_string())?;

    let mut top_files = vec!["negative_controls.json".into(), "RELEASE_EVIDENCE.md".into()];
    let _ = write_sha256_manifest(&rel_dir, &top_files);
    top_files.clear();

    println!("Release staging complete for {} -> {:?}", version_tag, rel_dir);
    Ok(())
}
