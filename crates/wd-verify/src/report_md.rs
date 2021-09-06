//! Markdown & CSV acceptance summary emitter formatted cleanly for repository reports.

use crate::gates::AcceptanceReport;
use crate::invariants_math::verify_math_and_table_invariants;
use std::path::Path;

pub fn write_markdown_and_csv_summaries(
    out_dir: &Path,
    report: &AcceptanceReport,
) -> Result<Vec<String>, String> {
    let mut emitted = Vec::new();
    let math_rep = verify_math_and_table_invariants();
    if !math_rep.all_passed {
        return Err(format!("math/table invariants check failed: {:?}", math_rep));
    }

    // 1. mission_matrix.csv
    let mut m_csv = String::from(
        "mission_id,aircraft_id,airport_icao,passed,score,gates_cleared,total_gates,airborne_s,hover_s,max_sink_mps,crash_reason\n",
    );
    for m in &report.mission_outcomes {
        m_csv.push_str(&format!(
            "{},{},{},{},{},{},{},{:.2},{:.2},{:.3},{:?}\n",
            m.mission_id,
            m.aircraft_id,
            m.airport_icao,
            m.passed,
            m.score,
            m.gates_cleared,
            m.total_gates,
            m.airborne_duration_s,
            m.hover_hold_s,
            m.max_touchdown_sink_mps,
            m.crash_reason
        ));
    }
    std::fs::write(out_dir.join("mission_matrix.csv"), m_csv).map_err(|e| e.to_string())?;
    emitted.push("mission_matrix.csv".into());

    // 2. acceptance_summary.md (strictly zero em dashes or unsupported superlatives)
    let mut md = String::new();
    md.push_str("# Windward Deck Verification Summary\n\n");
    md.push_str(&format!("Generated (UTC): `{}`\n\n", report.generated_utc));
    md.push_str("## Gate Results (G01 to G06)\n\n");
    md.push_str("| Gate | Description | Status | Summary |\n");
    md.push_str("|---|---|---|---|\n");
    for g in &report.gates {
        md.push_str(&format!(
            "| `{}` | {} | **{}** | {} |\n",
            g.gate_id,
            g.title,
            if g.passed { "PASS" } else { "FAIL" },
            g.summary
        ));
    }
    md.push_str("\n## Mathematical and Numerical Invariants\n\n");
    md.push_str(&format!(
        "- WGS84 Geodetic/ECEF/NED roundtrip max error: `{:.6e} m`\n",
        math_rep.wgs84_roundtrip_max_err_m
    ));
    md.push_str(&format!(
        "- ISA 1976 Datum & Pressure Monotonicity: datum=`{}`, monotonic=`{}`\n",
        math_rep.isa_datum_ok, math_rep.isa_pressure_monotonic
    ));
    md.push_str(&format!(
        "- Quaternion Orthogonality Error: `{:.6e}`\n",
        math_rep.quaternion_ortho_err
    ));
    md.push_str("\n## JSBSim Differential Comparison (G02)\n\n");
    md.push_str("| Case | Aircraft | Expected | Observed | Error | Tol | Status |\n");
    md.push_str("|---|---|---|---|---|---|---|\n");
    for c in &report.g02.jsbsim_report.cases {
        md.push_str(&format!(
            "| `{}` | `{}` | {:.4} {} | {:.4} {} | {:.4} | {:.4} | {} |\n",
            c.case_id,
            c.aircraft_id,
            c.expected_value,
            c.unit,
            c.observed_value,
            c.unit,
            c.abs_error,
            c.tolerance,
            if c.passed { "PASS" } else { "FAIL" }
        ));
    }

    md.push_str("\n## Rendering and Headless Benchmarks (G05)\n\n");
    md.push_str(&format!(
        "- Headless 120 Hz Simulation: `{:.1} steps/s` (`{:.1}x realtime`, `{:.4} ms/step`)\n",
        report.g05_benchmarks.headless_sim.steps_per_sec,
        report.g05_benchmarks.headless_sim.realtime_factor,
        report.g05_benchmarks.headless_sim.ms_per_step
    ));
    md.push_str(&format!(
        "- CPU Software Reference (`wd-render-soft`): `{}x{}`, mean `{:.2} ms/frame`, worst `{:.2} ms/frame`, triangles `{}`\n",
        report.g05_benchmarks.cpu_soft_render.width,
        report.g05_benchmarks.cpu_soft_render.height,
        report.g05_benchmarks.cpu_soft_render.mean_frame_ms,
        report.g05_benchmarks.cpu_soft_render.worst_frame_ms,
        report.g05_benchmarks.cpu_soft_render.last_triangle_count
    ));
    md.push_str(&format!(
        "- Hardware GPU Renderer (`wd-render-gpu`): available=`{}`, adapter=`{}` (`{}` / `{}`), mean `{:.2} ms/frame`, vertices `{}`\n",
        report.g05_benchmarks.hardware_gpu_render.available,
        report.g05_benchmarks.hardware_gpu_render.adapter_name,
        report.g05_benchmarks.hardware_gpu_render.backend,
        report.g05_benchmarks.hardware_gpu_render.device_type,
        report.g05_benchmarks.hardware_gpu_render.mean_frame_ms,
        report.g05_benchmarks.hardware_gpu_render.vertex_count
    ));

    std::fs::write(out_dir.join("acceptance_summary.md"), md).map_err(|e| e.to_string())?;
    emitted.push("acceptance_summary.md".into());
    Ok(emitted)
}
