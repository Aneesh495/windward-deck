//! Telemetry export (`export-acmi`), emergency drills (`drill`), logbook (`logbook`),
//! syllabus (`curriculum`), and terminal procedures (`procedures`) CLI subcommands.

use std::path::Path;
use wd_aircraft::{build_aircraft_systems_dossier, get_aircraft_by_id, ShippedAircraftId};
use wd_logbook::{evaluate_pilot_currency, PilotLogbook};
use wd_math::{AtmosphereState, WindField};
use wd_missions::{all_missions, CampaignProgress};
use wd_nav::{build_all_airport_msas, terminal_procedures_for_airport};
use wd_scenery::{get_airport_by_icao, SceneryWorld};
use wd_sim::{ControlInputs, FlightSimulator, SimProfile};
use wd_telemetry::{encode_ownship_report, export_tacview_acmi, summarize_fdr, FlightDataRecorder};
use wd_training::{
    build_training_syllabus, evaluate_student_syllabus, run_emergency_drill, EmergencyDrillKind,
};

pub fn handle_export_acmi(
    aircraft_id: &str,
    airport_icao: &str,
    duration_s: f64,
    out_acmi: &Path,
    out_csv: Option<&Path>,
    out_gdl90: Option<&Path>,
) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft_id).map_err(|e| e.to_string())?;
    let ap = get_airport_by_icao(airport_icao).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(ap.clone());
    let mut sim = FlightSimulator::new(spec, SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 7)
        .map_err(|e| e.to_string())?;
    sim.place_in_flight(0.0, 0.0, ap.elevation_m + 650.0, ap.primary_runway().end_a.heading_true_deg, 1.5, 5.0, 48.0, false);

    let mut fdr = FlightDataRecorder::new(aircraft_id, ap.datum, 10.0);
    let ticks = (duration_s.clamp(2.0, 120.0) * 120.0) as usize;
    let inp = ControlInputs {
        throttle: 0.78,
        aileron: 0.06,
        gear_down: false,
        ..Default::default()
    };
    for _ in 0..ticks {
        sim.step_fixed(&inp, &world).map_err(|e| e.to_string())?;
        fdr.record(&sim.state, &sim.last_telemetry);
    }

    if let Some(par) = out_acmi.parent() {
        std::fs::create_dir_all(par).map_err(|e| e.to_string())?;
    }
    let acmi = export_tacview_acmi(&fdr, &format!("Windward {} @ {}", aircraft_id, ap.icao));
    std::fs::write(out_acmi, acmi).map_err(|e| e.to_string())?;

    if let Some(csv_p) = out_csv {
        std::fs::write(csv_p, fdr.to_csv()).map_err(|e| e.to_string())?;
    }
    if let Some(bin_p) = out_gdl90 {
        let mut gdl = Vec::new();
        for s in &fdr.samples {
            gdl.extend_from_slice(&encode_ownship_report(s, 0xA1720F));
        }
        std::fs::write(bin_p, gdl).map_err(|e| e.to_string())?;
    }
    let sum = summarize_fdr(&fdr.samples);
    println!(
        "Exported {} FDR samples ({:.1}s, max_alt={:.0}ft, fuel={:.2}kg) -> {:?}",
        fdr.samples.len(),
        sum.total_duration_s,
        sum.max_alt_msl_ft,
        sum.total_fuel_burned_kg,
        out_acmi
    );
    Ok(())
}

pub fn handle_drill(drill_name: Option<&str>, json_out: bool) -> Result<(), String> {
    let drills = match drill_name.map(|s| s.to_ascii_lowercase()).as_deref() {
        Some("engine") => vec![EmergencyDrillKind::PistonEngineOutGlide],
        Some("autorot") | Some("autorotation") => vec![EmergencyDrillKind::HelicopterAutorotationRecovery],
        Some("microburst") | Some("windshear") => vec![EmergencyDrillKind::ApproachMicroburstEscape],
        Some("pitot") => vec![EmergencyDrillKind::PitotBlockagePartialPanel],
        _ => vec![
            EmergencyDrillKind::PistonEngineOutGlide,
            EmergencyDrillKind::HelicopterAutorotationRecovery,
            EmergencyDrillKind::ApproachMicroburstEscape,
            EmergencyDrillKind::PitotBlockagePartialPanel,
        ],
    };
    let mut outcomes = Vec::new();
    for d in drills {
        let res = run_emergency_drill(d)?;
        outcomes.push(res);
    }
    if json_out {
        println!("{}", serde_json::to_string_pretty(&outcomes).map_err(|e| e.to_string())?);
    } else {
        for o in &outcomes {
            println!(
                "Drill {:?} ({}): survived={} min_rrpm={:.1}% final_agl={:.0}ft crash={:?}",
                o.drill, o.aircraft_id, o.survived, o.min_rotor_rpm_pct, o.final_agl_ft, o.crash
            );
        }
    }
    if outcomes.iter().any(|o| !o.survived) {
        return Err("one or more emergency drills resulted in unsafe crash".into());
    }
    Ok(())
}

pub fn handle_logbook_and_curriculum(sample_run: bool, json_out: bool) -> Result<(), String> {
    let mut lb = PilotLogbook::new("Windward Check Pilot", "WD-ATP-2026");
    let mut prog = CampaignProgress::new();
    if sample_run {
        for m in all_missions().into_iter().take(8) {
            prog.record_attempt(&m.id, true, 90, 55.0);
            lb.append_flight(
                m.aircraft_id.as_str(),
                wd_aircraft::get_aircraft_by_id(m.aircraft_id.as_str()).unwrap().family,
                &m.airport_icao,
                &m.airport_icao,
                120.0,
                false,
                1,
                8.0,
                Some(&m.id),
                "Lesson verified",
            );
        }
    }
    lb.verify_hash_chain()?;
    let cur = evaluate_pilot_currency(&lb);
    let syl = evaluate_student_syllabus(&prog);
    let _all_mod = build_training_syllabus();
    let _dos = build_aircraft_systems_dossier(
        &get_aircraft_by_id(ShippedAircraftId::Wd172Skycrest.as_str()).unwrap(),
    );

    if json_out {
        let v = serde_json::json!({ "totals": lb.totals(), "currency": cur, "syllabus": syl });
        println!("{}", serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Logbook: {} entries | {:.2} hrs | Currency day={} ifr={} | Syllabus {}/{} completed (grad={})",
            lb.entries.len(),
            lb.totals().total_hours,
            cur.day_passenger_current,
            cur.ifr_approach_current,
            syl.completed_modules.len(),
            syl.total_modules,
            syl.graduation_ready
        );
    }
    Ok(())
}

pub fn handle_procedures(icao: &str, json_out: bool) -> Result<(), String> {
    let procs = terminal_procedures_for_airport(icao)?;
    let msas = build_all_airport_msas()?;
    let msa = msas.into_iter().find(|m| m.airport_icao == icao.to_ascii_uppercase());
    if json_out {
        let v = serde_json::json!({ "procedures": procs, "quadrant_msa": msa });
        println!("{}", serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?);
    } else {
        for p in &procs {
            println!("  {} ({:?}, RWY {}): {} fixes", p.proc_id, p.kind, p.runway_designator, p.fixes.len());
        }
        if let Some(m) = msa {
            println!(
                "  25-NM Quadrant MSA (ft): NE={:.0} SE={:.0} SW={:.0} NW={:.0}",
                m.ne_000_090_ft, m.se_090_180_ft, m.sw_180_270_ft, m.nw_270_360_ft
            );
        }
    }
    Ok(())
}
