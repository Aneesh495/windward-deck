//! Energy-height (`H_e`) & specific excess power (`P_s`) trajectory profiler
//! plus OGC KML 3D flight-path exporter for GIS debrief inspection.

use crate::fdr::{FdrSample, FlightDataRecorder};
use serde::{Deserialize, Serialize};

const GRAVITY: f64 = 9.80665;
const FT_TO_M: f64 = 0.3048;
const KT_TO_MPS: f64 = 0.514444;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EnergyProfilePoint {
    pub sim_time_s: f64,
    pub specific_energy_m: f64,
    pub specific_excess_power_mps: f64,
    pub turn_rate_dps: f64,
    pub vertical_g_load: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightEnvelopeProfileSummary {
    pub aircraft_id: String,
    pub total_duration_s: f64,
    pub peak_specific_energy_m: f64,
    pub peak_excess_power_mps: f64,
    pub min_excess_power_mps: f64,
    pub peak_load_factor_g: f64,
    pub min_load_factor_g: f64,
    pub max_turn_rate_dps: f64,
    pub samples: Vec<EnergyProfilePoint>,
}

/// Computes total specific energy `H_e = h + V^2/(2g)` and instantaneous specific excess
/// power `P_s = dH_e/dt` across recorded FDR samples.
pub fn profile_fdr_energy_envelope(fdr: &FlightDataRecorder) -> FlightEnvelopeProfileSummary {
    let mut points = Vec::with_capacity(fdr.samples.len());
    let mut peak_he = f64::NEG_INFINITY;
    let mut peak_ps = f64::NEG_INFINITY;
    let mut min_ps = f64::INFINITY;
    let mut peak_g = 1.0_f64;
    let mut min_g = 1.0_f64;
    let mut max_turn = 0.0_f64;

    let specific_energy = |s: &FdrSample| -> f64 {
        let h_m = s.alt_msl_ft * FT_TO_M;
        let v_mps = s.tas_kt * KT_TO_MPS;
        h_m + (v_mps * v_mps) / (2.0 * GRAVITY)
    };

    for (idx, s) in fdr.samples.iter().enumerate() {
        let he = specific_energy(s);
        let (ps, tr) = if idx > 0 {
            let prev = &fdr.samples[idx - 1];
            let dt = (s.sim_time_s - prev.sim_time_s).max(1e-4);
            let he_prev = specific_energy(prev);
            let d_hdg = (s.heading_deg - prev.heading_deg + 540.0).rem_euclid(360.0) - 180.0;
            ((he - he_prev) / dt, (d_hdg / dt).abs())
        } else {
            (0.0, 0.0)
        };

        peak_he = peak_he.max(he);
        peak_ps = peak_ps.max(ps);
        min_ps = min_ps.min(ps);
        peak_g = peak_g.max(s.load_factor_g);
        min_g = min_g.min(s.load_factor_g);
        max_turn = max_turn.max(tr);

        points.push(EnergyProfilePoint {
            sim_time_s: s.sim_time_s,
            specific_energy_m: he,
            specific_excess_power_mps: ps,
            turn_rate_dps: tr,
            vertical_g_load: s.load_factor_g,
        });
    }

    let duration = if fdr.samples.len() >= 2 {
        (fdr.samples.last().unwrap().sim_time_s - fdr.samples.first().unwrap().sim_time_s).max(0.0)
    } else {
        0.0
    };
    if !peak_he.is_finite() {
        peak_he = 0.0;
        peak_ps = 0.0;
        min_ps = 0.0;
    }

    FlightEnvelopeProfileSummary {
        aircraft_id: fdr.aircraft_id.clone(),
        total_duration_s: duration,
        peak_specific_energy_m: peak_he,
        peak_excess_power_mps: peak_ps,
        min_excess_power_mps: min_ps,
        peak_load_factor_g: peak_g,
        min_load_factor_g: min_g,
        max_turn_rate_dps: max_turn,
        samples: points,
    }
}

/// Exports recorded WGS84 latitude/longitude/altitude track as OGC KML 2.2 XML for 3D Earth viewing.
pub fn export_fdr_kml(fdr: &FlightDataRecorder, track_name: &str) -> String {
    let mut kml = String::new();
    kml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    kml.push_str("<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n");
    kml.push_str("  <Document>\n");
    kml.push_str(&format!("    <name>{} - {}</name>\n", track_name, fdr.aircraft_id));
    kml.push_str("    <Style id=\"windwardTrack\">\n");
    kml.push_str("      <LineStyle><color>ff00d4ff</color><width>3</width></LineStyle>\n");
    kml.push_str("      <PolyStyle><color>4400aaff</color></PolyStyle>\n");
    kml.push_str("    </Style>\n");
    kml.push_str("    <Placemark>\n");
    kml.push_str(&format!("      <name>{}</name>\n", track_name));
    kml.push_str("      <styleUrl>#windwardTrack</styleUrl>\n");
    kml.push_str("      <LineString>\n");
    kml.push_str("        <extrude>1</extrude>\n");
    kml.push_str("        <tessellate>1</tessellate>\n");
    kml.push_str("        <altitudeMode>absolute</altitudeMode>\n");
    kml.push_str("        <coordinates>\n");
    for s in &fdr.samples {
        let alt_m = s.alt_msl_ft * FT_TO_M;
        kml.push_str(&format!("          {:.6},{:.6},{:.2}\n", s.lon_deg, s.lat_deg, alt_m));
    }
    kml.push_str("        </coordinates>\n");
    kml.push_str("      </LineString>\n");
    kml.push_str("    </Placemark>\n");
    kml.push_str("  </Document>\n");
    kml.push_str("</kml>\n");
    kml
}
