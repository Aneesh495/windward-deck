//! Pitot-static/AHRS instrument readouts, annunciators, annotations, and accessibility palette.

use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_controls::ControllerStatus;
use wd_math::wrap_360;
use wd_scenery::PapiIndication;
use wd_sim::{ControlInputs, RigidBodyState, SimTelemetry};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AccessibilitySettings {
    pub high_contrast_gauges: bool,
    pub hud_font_scale: f32,
    pub colorblind_safe_markers: bool,
    pub show_instrument_annotations: bool,
    pub telemetry_narration_mode: bool,
}

impl Default for AccessibilitySettings {
    fn default() -> Self {
        Self {
            high_contrast_gauges: false,
            hud_font_scale: 1.0,
            colorblind_safe_markers: false,
            show_instrument_annotations: true,
            telemetry_narration_mode: false,
        }
    }
}

impl AccessibilitySettings {
    pub fn validate(&mut self) {
        self.hud_font_scale = self.hud_font_scale.clamp(0.85, 1.75);
    }

    pub fn papi_label(self, papi: PapiIndication) -> &'static str {
        if self.colorblind_safe_markers {
            match papi {
                PapiIndication::TooHighFourWhite => "4W [HIGH ++]",
                PapiIndication::SlightlyHighThreeWhiteOneRed => "3W1R [HIGH +]",
                PapiIndication::OnGlideTwoWhiteTwoRed => "2W2R [ON GLIDE]",
                PapiIndication::SlightlyLowOneWhiteThreeRed => "1W3R [LOW -]",
                PapiIndication::TooLowFourRed => "4R [LOW --]",
            }
        } else {
            match papi {
                PapiIndication::TooHighFourWhite => "PAPI: W W W W (High)",
                PapiIndication::SlightlyHighThreeWhiteOneRed => "PAPI: W W W R (Sl. High)",
                PapiIndication::OnGlideTwoWhiteTwoRed => "PAPI: W W R R (On Slope)",
                PapiIndication::SlightlyLowOneWhiteThreeRed => "PAPI: W R R R (Sl. Low)",
                PapiIndication::TooLowFourRed => "PAPI: R R R R (Low)",
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AnnunciatorAlert {
    pub code: String,
    pub message: String,
    pub critical: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InstrumentAnnotation {
    pub gauge_id: String,
    pub title: String,
    pub readout: String,
    pub guidance_hint: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CockpitInstruments {
    pub ias_kt: f64,
    pub tas_kt: f64,
    pub mach: f64,
    pub baro_alt_ft: f64,
    pub radar_alt_agl_ft: f64,
    pub kollsman_inhg: f64,
    pub vsi_fpm: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub heading_mag_deg: f64,
    pub heading_true_deg: f64,
    pub slip_ball_norm: f64,
    pub engine_rpm_or_n1_pct: f64,
    pub rotor_rpm_pct: f64,
    pub fuel_total_kg: f64,
    pub fuel_flow_kgph: f64,
    pub bus_volts: f64,
    pub flaps_deg: f64,
    pub gear_down_lights: bool,
    pub parking_brake_on: bool,
    pub papi: Option<PapiIndication>,
    pub annunciators: Vec<AnnunciatorAlert>,
    pub annotations: Vec<InstrumentAnnotation>,
}

impl CockpitInstruments {
    pub fn update_from_sim(
        prev: Option<&Self>,
        spec: &AircraftSpec,
        state: &RigidBodyState,
        tel: &SimTelemetry,
        inputs: &ControlInputs,
        mag_var_deg: f64,
        kollsman_inhg: f64,
        papi: Option<PapiIndication>,
        ctrl_status: ControllerStatus,
        dt: f64,
    ) -> Self {
        let alpha_lag = (dt * 6.0).clamp(0.05, 1.0);
        let ias_lagged = match prev {
            Some(p) => p.ias_kt + (tel.ias_kt - p.ias_kt) * alpha_lag,
            None => tel.ias_kt,
        };
        let vsi_lagged = match prev {
            Some(p) => p.vsi_fpm + (tel.vsi_fpm - p.vsi_fpm) * (dt * 3.5).clamp(0.05, 1.0),
            None => tel.vsi_fpm,
        };

        // Barometric altimeter error from Kollsman setting (1 inHg ~ 1000 ft)
        let baro_offset_ft = (kollsman_inhg - 29.92) * 1000.0;
        let baro_alt_ft = tel.altitude_msl_ft + baro_offset_ft;
        let heading_mag_deg = wrap_360(tel.heading_true_deg - mag_var_deg);
        let slip_ball_norm = (-tel.beta_deg / 12.0).clamp(-1.0, 1.0);

        let flaps_deg = if let Some(&max_flap) = spec.aero.flap_detents_deg.last() {
            state.flaps_actual * max_flap
        } else {
            0.0
        };

        let mut annunciators = Vec::new();
        if tel.stall_warning {
            annunciators.push(AnnunciatorAlert {
                code: "STALL".into(),
                message: "STALL WARN - LOWER NOSE".into(),
                critical: true,
            });
        }
        if tel.vrs_warning {
            annunciators.push(AnnunciatorAlert {
                code: "VRS".into(),
                message: "VORTEX RING STATE - FORWARD CYCLIC / LOWER COL".into(),
                critical: true,
            });
        }
        if tel.low_rotor_rpm_warning {
            annunciators.push(AnnunciatorAlert {
                code: "LOW RPM".into(),
                message: "LOW ROTOR RPM - LOWER COLLECTIVE".into(),
                critical: true,
            });
        }
        if tel.overspeed_warning {
            annunciators.push(AnnunciatorAlert {
                code: "OVSPD".into(),
                message: "AIRSPEED / ROTOR OVERSPEED".into(),
                critical: true,
            });
        }
        if !spec.fuel.total_capacity_kg().eq(&0.0) && tel.fuel_remaining_kg < spec.fuel.total_capacity_kg() * 0.12 {
            annunciators.push(AnnunciatorAlert {
                code: "LOW FUEL".into(),
                message: "FUEL LOW".into(),
                critical: false,
            });
        }
        if state.bus_volts < spec.electrical.bus_nominal_volts * 0.75 {
            annunciators.push(AnnunciatorAlert {
                code: "VOLTS".into(),
                message: "LOW BUS VOLTAGE".into(),
                critical: false,
            });
        }
        if matches!(
            ctrl_status,
            ControllerStatus::DisconnectedSafeHold | ControllerStatus::InvalidSignalHold
        ) {
            annunciators.push(AnnunciatorAlert {
                code: "CTRL HOLD".into(),
                message: "CONTROLLER DISCONNECT - NEUTRAL TRIM HOLD".into(),
                critical: true,
            });
        }

        let mut annotations = vec![
            InstrumentAnnotation {
                gauge_id: "ASI".into(),
                title: "Airspeed".into(),
                readout: format!("{:.0} KIAS", ias_lagged),
                guidance_hint: if spec.family.is_rotorcraft() {
                    format!("Vy {:.0} kt / Vne {:.0} kt", spec.limits.vy_kt, spec.limits.vne_kt)
                } else {
                    format!("Vr {:.0} / Vy {:.0} / Vs1 {:.0}", spec.limits.vr_kt, spec.limits.vy_kt, spec.limits.vs1_kt)
                },
            },
            InstrumentAnnotation {
                gauge_id: "AI".into(),
                title: "Attitude".into(),
                readout: format!("P {:+.1} / R {:+.1} deg", tel.pitch_deg, tel.roll_deg),
                guidance_hint: "Horizon bar shows pitch and bank relative to local tangent.".into(),
            },
            InstrumentAnnotation {
                gauge_id: "ALT".into(),
                title: "Altimeter".into(),
                readout: format!("{:.0} ft MSL ({:.0} AGL)", baro_alt_ft, tel.altitude_agl_ft),
                guidance_hint: format!("Baro {:.2} inHg", kollsman_inhg),
            },
            InstrumentAnnotation {
                gauge_id: "VSI".into(),
                title: "Vertical Speed".into(),
                readout: format!("{:+.0} fpm", vsi_lagged),
                guidance_hint: "Rate of climb or descent in feet per minute.".into(),
            },
        ];

        if spec.family.is_rotorcraft() {
            annotations.push(InstrumentAnnotation {
                gauge_id: "RRPM".into(),
                title: "Rotor RPM".into(),
                readout: format!("{:.0}%", tel.rotor_rpm_pct),
                guidance_hint: "Keep 95-105% in hover; guard >85% during autorotation.".into(),
            });
        } else {
            annotations.push(InstrumentAnnotation {
                gauge_id: "ENG".into(),
                title: "Power".into(),
                readout: format!("{:.0}%", tel.engine_power_pct),
                guidance_hint: format!("Flaps {:.0} deg | Gear {}", flaps_deg, if state.gear_actual > 0.8 { "DN" } else { "UP" }),
            });
        }

        Self {
            ias_kt: ias_lagged,
            tas_kt: tel.tas_kt,
            mach: tel.mach,
            baro_alt_ft,
            radar_alt_agl_ft: tel.altitude_agl_ft,
            kollsman_inhg,
            vsi_fpm: vsi_lagged,
            pitch_deg: tel.pitch_deg,
            roll_deg: tel.roll_deg,
            heading_mag_deg,
            heading_true_deg: tel.heading_true_deg,
            slip_ball_norm,
            engine_rpm_or_n1_pct: tel.engine_power_pct,
            rotor_rpm_pct: tel.rotor_rpm_pct,
            fuel_total_kg: tel.fuel_remaining_kg,
            fuel_flow_kgph: tel.fuel_flow_kgph,
            bus_volts: state.bus_volts,
            flaps_deg,
            gear_down_lights: state.gear_actual > 0.9,
            parking_brake_on: inputs.parking_brake,
            papi,
            annunciators,
            annotations,
        }
    }
}
