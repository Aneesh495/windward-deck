//! Integrated avionics suite: Flight Director cues, V-speed tape bugs, and radio/CDI state.

use crate::instruments::CockpitInstruments;
use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::wrap_pi;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VSpeedBug {
    pub label: String,
    pub speed_kt: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightDirectorCue {
    pub enabled: bool,
    pub target_heading_deg: f64,
    pub target_altitude_ft: f64,
    pub target_airspeed_kt: f64,
    pub pitch_cmd_deg: f64,
    pub roll_cmd_deg: f64,
}

impl Default for FlightDirectorCue {
    fn default() -> Self {
        Self {
            enabled: false,
            target_heading_deg: 360.0,
            target_altitude_ft: 3000.0,
            target_airspeed_kt: 110.0,
            pitch_cmd_deg: 0.0,
            roll_cmd_deg: 0.0,
        }
    }
}

impl FlightDirectorCue {
    pub fn update(&mut self, inst: &CockpitInstruments) {
        if !self.enabled {
            self.pitch_cmd_deg = 0.0;
            self.roll_cmd_deg = 0.0;
            return;
        }
        let hdg_err_deg = wrap_pi((self.target_heading_deg - inst.heading_mag_deg).to_radians())
            .to_degrees();
        self.roll_cmd_deg = (hdg_err_deg * 0.65).clamp(-25.0, 25.0);

        let alt_err_ft = self.target_altitude_ft - inst.baro_alt_ft;
        let desired_vsi_fpm = (alt_err_ft * 1.4).clamp(-1200.0, 1200.0);
        let vsi_err = desired_vsi_fpm - inst.vsi_fpm;
        self.pitch_cmd_deg = (vsi_err * 0.008).clamp(-10.0, 15.0);
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AvionicsSuite {
    pub fd: FlightDirectorCue,
    pub v_bugs: Vec<VSpeedBug>,
    pub nav1_ident: String,
    pub nav1_cdi_dots: f64,
    pub nav1_gs_dots: Option<f64>,
    pub nav1_dme_nm: f64,
    pub nav1_to_from: String,
    pub transponder_squawk: String,
}

impl AvionicsSuite {
    pub fn for_aircraft(spec: &AircraftSpec) -> Self {
        let mut bugs = vec![
            VSpeedBug { label: "VS0".into(), speed_kt: spec.limits.vs0_kt },
            VSpeedBug { label: "VR".into(), speed_kt: spec.limits.vr_kt },
            VSpeedBug { label: "VY".into(), speed_kt: spec.limits.vy_kt },
            VSpeedBug { label: "VNO".into(), speed_kt: spec.limits.vno_kt },
        ];
        if spec.limits.vfe_kt > 1.0 {
            bugs.push(VSpeedBug { label: "VFE".into(), speed_kt: spec.limits.vfe_kt });
        }
        Self {
            fd: FlightDirectorCue::default(),
            v_bugs: bugs,
            nav1_ident: "PAE".into(),
            nav1_cdi_dots: 0.0,
            nav1_gs_dots: None,
            nav1_dme_nm: 0.0,
            nav1_to_from: "TO".into(),
            transponder_squawk: "1200".into(),
        }
    }
}
