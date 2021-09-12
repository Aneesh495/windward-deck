//! Tacview ACMI 2.2 text trajectory exporter for 3D post-flight debrief analysis.

use crate::fdr::FlightDataRecorder;

pub fn export_tacview_acmi(fdr: &FlightDataRecorder, title: &str) -> String {
    let mut out = String::new();
    out.push_str("FileType=text/acmi/tacview\n");
    out.push_str("FileVersion=2.2\n");
    out.push_str("0,ReferenceTime=2026-01-01T12:00:00Z\n");
    out.push_str(&format!("0,Title={}\n", title));
    out.push_str(&format!(
        "101,Name={},Type=Air+FixedWing,Color=Blue\n",
        fdr.aircraft_id
    ));

    for s in &fdr.samples {
        out.push_str(&format!("#{:0.2}\n", s.sim_time_s));
        let alt_m = s.alt_msl_ft * 0.3048;
        out.push_str(&format!(
            "101,T={:.6}|{:.6}|{:.2}|{:.2}|{:.2}|{:.2}\n",
            s.lon_deg, s.lat_deg, alt_m, s.roll_deg, s.pitch_deg, s.heading_deg
        ));
    }
    out
}
