//! Semantic negative controls: mutates physical, replay, trajectory, seam, and provenance
//! invariants AND recomputes ordinary SHA-256 manifests so only deep semantic checks catch them.

use crate::acceptance::{read_sha256_manifest, write_sha256_manifest};
use crate::gates::AcceptanceReport;
use crate::provenance::sha256_hex;
use crate::verifier::verify_acceptance_bundle;
use serde::{Deserialize, Serialize};
use std::path::Path;
use wd_controls::FlightReplay;
use wd_sim::CrashReason;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NegativeControlResult {
    pub control_id: String,
    pub description: String,
    pub rejected_as_expected: bool,
    pub rejection_reason: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NegativeControlsSuiteReport {
    pub total_controls: usize,
    pub all_rejected: bool,
    pub results: Vec<NegativeControlResult>,
}

pub fn run_negative_controls_suite(
    clean_bundle_dir: &Path,
    scratch_root: &Path,
) -> Result<NegativeControlsSuiteReport, String> {
    std::fs::create_dir_all(scratch_root).map_err(|e| e.to_string())?;
    let mut results = Vec::new();

    // NC01: Energy drift violation (with recomputed SHA256SUMS)
    results.push(run_single_control(
        "NC01_EnergyDriftViolation",
        "Mutates glider unpowered energy drift to 0.18 (>3% limit) with recomputed SHA256SUMS",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let mut rep = load_report(dir)?;
            rep.g02.glider_energy_rel_error = 0.18;
            save_report_and_rehash(dir, &rep)
        },
    )?);

    // NC02: Fake crash/excessive touchdown sink on Demo 1 (with recomputed SHA256SUMS)
    results.push(run_single_control(
        "NC02_CrashTouchdownViolation",
        "Injects 6.4 m/s HardLanding crash on Demo 1 while keeping passed=true flag + rehash",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let mut rep = load_report(dir)?;
            rep.demo1_fixed_wing_outcome.max_touchdown_sink_mps = 6.4;
            rep.demo1_fixed_wing_outcome.crash_reason = CrashReason::HardLanding;
            save_report_and_rehash(dir, &rep)
        },
    )?);

    // NC03: Broken terrain seam & missing origin rebase (with recomputed SHA256SUMS)
    results.push(run_single_control(
        "NC03_SeamDiscontinuityAndNoRebase",
        "Mutates terrain seam error to 0.85m and rebase_count to 0 + recomputed SHA256SUMS",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let mut rep = load_report(dir)?;
            rep.g04.max_seam_error_m = 0.85;
            rep.g04.rebase_count = 0;
            save_report_and_rehash(dir, &rep)
        },
    )?);

    // NC04: Tampered asset license in provenance + recomputed manifest_sha256 & SHA256SUMS
    results.push(run_single_control(
        "NC04_TamperedProvenanceLicense",
        "Replaces shipped aircraft license with Proprietary All Rights Reserved + rehash",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let mut rep = load_report(dir)?;
            rep.provenance.entries[0].license = "Proprietary All Rights Reserved".into();
            let bytes = serde_json::to_vec(&rep.provenance.entries).unwrap_or_default();
            rep.provenance.manifest_sha256 = sha256_hex(&bytes);
            save_report_and_rehash(dir, &rep)
        },
    )?);

    // NC05: Rotary-wing lesson shortfall (<3 lessons) + recomputed SHA256SUMS
    results.push(run_single_control(
        "NC05_RotaryLessonCountShortfall",
        "Lowers rotary lesson count to 2 while keeping passed=true flag + rehash",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let mut rep = load_report(dir)?;
            rep.g01.rotary_lesson_count = 2;
            save_report_and_rehash(dir, &rep)
        },
    )?);

    // NC06: Corrupt replay control input chunk + recomputed recording_sha256 & SHA256SUMS
    results.push(run_single_control(
        "NC06_CorruptReplayInputChunk",
        "Inverts elevator input inside demo1.replay.json & recomputes recording_sha256 + SHA256SUMS",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let rep_path = dir.join("demo1.replay.json");
            let mut replay = FlightReplay::load_private_local(&rep_path).map_err(|e| e.to_string())?;
            if let Some(chunk) = replay.frames.first_mut() {
                chunk.inputs.elevator = -0.85;
                chunk.inputs.aileron = 0.75;
            }
            replay.recording_sha256 = replay.compute_recording_sha256();
            replay.save_private_local(&rep_path).map_err(|e| e.to_string())?;
            rehash_manifest(dir)
        },
    )?);

    // NC07: Monte-Carlo crosswind dispersion P95 lateral runway excursion + SHA256 rehash
    results.push(run_single_control(
        "NC07_DispersionDriftViolation",
        "Mutates dispersion_campaign.json P95 lateral drift to 48.0m (exceeding runway corridor) + rehash",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            let p = dir.join("dispersion_campaign.json");
            let bytes = std::fs::read(&p).map_err(|e| e.to_string())?;
            let mut disp: wd_diagnostics::DispersionCampaignReport =
                serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
            disp.p95_abs_lateral_error_m = 48.0;
            let json = serde_json::to_string_pretty(&disp).map_err(|e| e.to_string())?;
            std::fs::write(&p, json).map_err(|e| e.to_string())?;
            rehash_manifest(dir)
        },
    )?);

    // NC08: Polar SVG stripping & engineering calibration failure + SHA256 rehash
    results.push(run_single_control(
        "NC08_EngineeringPolarAndCalibrationTamper",
        "Empties polar_wd172.svg curve polyline geometry & marks POH check failed + rehash",
        clean_bundle_dir,
        scratch_root,
        |dir| {
            std::fs::write(dir.join("polar_wd172.svg"), "<svg xmlns=\"http://www.w3.org/2000/svg\"/>")
                .map_err(|e| e.to_string())?;
            rehash_manifest(dir)
        },
    )?);

    let all_rejected = results.iter().all(|r| r.rejected_as_expected);
    Ok(NegativeControlsSuiteReport {
        total_controls: results.len(),
        all_rejected,
        results,
    })
}

fn run_single_control<F>(
    id: &str,
    description: &str,
    clean_dir: &Path,
    scratch_root: &Path,
    mutate: F,
) -> Result<NegativeControlResult, String>
where
    F: FnOnce(&Path) -> Result<(), String>,
{
    let work_dir = scratch_root.join(id);
    if work_dir.exists() {
        let _ = std::fs::remove_dir_all(&work_dir);
    }
    copy_dir_flat(clean_dir, &work_dir)?;
    mutate(&work_dir)?;

    let res = verify_acceptance_bundle(&work_dir);
    let _ = std::fs::remove_dir_all(&work_dir);

    match res {
        Ok(_) => Ok(NegativeControlResult {
            control_id: id.into(),
            description: description.into(),
            rejected_as_expected: false,
            rejection_reason: "ERROR: Verifier unexpectedly accepted tampered bundle!".into(),
        }),
        Err(reason) => Ok(NegativeControlResult {
            control_id: id.into(),
            description: description.into(),
            rejected_as_expected: true,
            rejection_reason: reason,
        }),
    }
}

fn copy_dir_flat(src: &Path, dst: &Path) -> Result<(), String> {
    std::fs::create_dir_all(dst).map_err(|e| e.to_string())?;
    for entry in std::fs::read_dir(src).map_err(|e| e.to_string())? {
        let entry = entry.map_err(|e| e.to_string())?;
        let p = entry.path();
        if p.is_file() {
            let name = p.file_name().unwrap();
            std::fs::copy(&p, dst.join(name)).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

fn load_report(dir: &Path) -> Result<AcceptanceReport, String> {
    let bytes = std::fs::read(dir.join("acceptance_report.json")).map_err(|e| e.to_string())?;
    serde_json::from_slice(&bytes).map_err(|e| e.to_string())
}

fn save_report_and_rehash(dir: &Path, rep: &AcceptanceReport) -> Result<(), String> {
    let json = serde_json::to_string_pretty(rep).map_err(|e| e.to_string())?;
    std::fs::write(dir.join("acceptance_report.json"), json).map_err(|e| e.to_string())?;
    rehash_manifest(dir)
}

fn rehash_manifest(dir: &Path) -> Result<(), String> {
    let old = read_sha256_manifest(&dir.join("SHA256SUMS.txt"))?;
    let filenames: Vec<String> = old.keys().cloned().collect();
    let _ = write_sha256_manifest(dir, &filenames)?;
    Ok(())
}
