//! Black-box Flight Data Recorder (FDR) ring buffer and CSV/JSON export.

use serde::{Deserialize, Serialize};
use wd_math::{GeoPoint, LocalTangentFrame};
use wd_sim::{RigidBodyState, SimTelemetry};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FdrSample {
    pub sim_time_s: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_msl_ft: f64,
    pub alt_agl_ft: f64,
    pub ias_kt: f64,
    pub tas_kt: f64,
    pub gs_kt: f64,
    pub vsi_fpm: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub heading_deg: f64,
    pub load_factor_g: f64,
    pub fuel_kg: f64,
    pub on_ground: bool,
}

#[derive(Debug, Clone)]
pub struct FlightDataRecorder {
    pub aircraft_id: String,
    pub frame: LocalTangentFrame,
    pub samples: Vec<FdrSample>,
    last_record_t_s: f64,
    sample_interval_s: f64,
}

impl FlightDataRecorder {
    pub fn new(aircraft_id: impl Into<String>, origin: GeoPoint, sample_hz: f64) -> Self {
        Self {
            aircraft_id: aircraft_id.into(),
            frame: LocalTangentFrame::new(origin),
            samples: Vec::new(),
            last_record_t_s: -1.0,
            sample_interval_s: 1.0 / sample_hz.clamp(1.0, 60.0),
        }
    }

    pub fn record(&mut self, state: &RigidBodyState, tel: &SimTelemetry) {
        if self.last_record_t_s >= 0.0 && tel.sim_time_s - self.last_record_t_s < self.sample_interval_s {
            return;
        }
        self.last_record_t_s = tel.sim_time_s;
        let geo = self.frame.ned_to_geo(state.pos_ned_m);
        self.samples.push(FdrSample {
            sim_time_s: tel.sim_time_s,
            lat_deg: geo.lat_deg,
            lon_deg: geo.lon_deg,
            alt_msl_ft: tel.altitude_msl_ft,
            alt_agl_ft: tel.altitude_agl_ft,
            ias_kt: tel.ias_kt,
            tas_kt: tel.tas_kt,
            gs_kt: tel.ground_speed_kt,
            vsi_fpm: tel.vsi_fpm,
            pitch_deg: tel.pitch_deg,
            roll_deg: tel.roll_deg,
            heading_deg: tel.heading_true_deg,
            load_factor_g: tel.load_factor_g,
            fuel_kg: tel.fuel_remaining_kg,
            on_ground: tel.on_ground,
        });
    }

    pub fn to_csv(&self) -> String {
        let mut out = String::from(
            "sim_time_s,lat_deg,lon_deg,alt_msl_ft,alt_agl_ft,ias_kt,tas_kt,gs_kt,vsi_fpm,pitch_deg,roll_deg,heading_deg,load_factor_g,fuel_kg,on_ground\n",
        );
        for s in &self.samples {
            out.push_str(&format!(
                "{:.3},{:.6},{:.6},{:.2},{:.2},{:.2},{:.2},{:.2},{:.1},{:.2},{:.2},{:.2},{:.3},{:.2},{}\n",
                s.sim_time_s,
                s.lat_deg,
                s.lon_deg,
                s.alt_msl_ft,
                s.alt_agl_ft,
                s.ias_kt,
                s.tas_kt,
                s.gs_kt,
                s.vsi_fpm,
                s.pitch_deg,
                s.roll_deg,
                s.heading_deg,
                s.load_factor_g,
                s.fuel_kg,
                s.on_ground
            ));
        }
        out
    }
}
