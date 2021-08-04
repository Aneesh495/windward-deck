//! Three-axis digital autopilot, Flight Level Change (FLC), ILS/approach capture,
//! rotorcraft hover-hold/altitude-hold controller, and steady-state trim solver.

use crate::integrator::{FlightSimulator, FIXED_SIM_DT};
use crate::state::{ControlInputs, SimTelemetry};
use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftSpec;
use wd_math::wrap_pi;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LateralApMode {
    #[default]
    RollWingLeveler,
    HeadingSelect,
    NavTrack,
    HoverPositionHold,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VerticalApMode {
    #[default]
    PitchAttitudeHold,
    AltitudeHold,
    VerticalSpeed,
    FlightLevelChange,
    GlideslopeCapture,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutopilotConfig {
    pub master_engaged: bool,
    pub yaw_damper_on: bool,
    pub auto_throttle_on: bool,
    pub envelope_protection_on: bool,
    pub lateral_mode: LateralApMode,
    pub vertical_mode: VerticalApMode,
    pub target_heading_deg: f64,
    pub target_altitude_ft: f64,
    pub target_vsi_fpm: f64,
    pub target_ias_kt: f64,
    pub nav_track_course_deg: f64,
    pub nav_cross_track_nm: f64,
    pub gs_deviation_dots: f64,
    pub hover_target_ned_m: [f64; 2],
}

impl Default for AutopilotConfig {
    fn default() -> Self {
        Self {
            master_engaged: false,
            yaw_damper_on: true,
            auto_throttle_on: false,
            envelope_protection_on: true,
            lateral_mode: LateralApMode::HeadingSelect,
            vertical_mode: VerticalApMode::AltitudeHold,
            target_heading_deg: 360.0,
            target_altitude_ft: 3000.0,
            target_vsi_fpm: 0.0,
            target_ias_kt: 110.0,
            nav_track_course_deg: 360.0,
            nav_cross_track_nm: 0.0,
            gs_deviation_dots: 0.0,
            hover_target_ned_m: [0.0, 0.0],
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct DigitalAutopilot {
    pub cfg: AutopilotConfig,
    pitch_i: f64,
    roll_i: f64,
    thr_i: f64,
    coll_i: f64,
}

impl DigitalAutopilot {
    pub fn reset_integrators(&mut self) {
        self.pitch_i = 0.0;
        self.roll_i = 0.0;
        self.thr_i = 0.0;
        self.coll_i = 0.0;
    }

    pub fn update_controls(
        &mut self,
        spec: &AircraftSpec,
        sim: &FlightSimulator,
        base_inputs: &ControlInputs,
        dt: f64,
    ) -> ControlInputs {
        let mut out = *base_inputs;
        let tel = &sim.last_telemetry;
        if !self.cfg.master_engaged {
            if self.cfg.yaw_damper_on {
                let yaw_rate = sim.state.omega_body_rps.z;
                out.rudder = (out.rudder - yaw_rate * 0.45).clamp(-1.0, 1.0);
            }
            return out;
        }

        if spec.family.is_rotorcraft() {
            return self.update_rotorcraft_ap(spec, sim, out, dt);
        }

        // Lateral mode -> target bank angle
        let desired_hdg = match self.cfg.lateral_mode {
            LateralApMode::RollWingLeveler => tel.heading_true_deg,
            LateralApMode::HeadingSelect => self.cfg.target_heading_deg,
            LateralApMode::NavTrack => {
                let intercept = (-self.cfg.nav_cross_track_nm * 22.0).clamp(-35.0, 35.0);
                self.cfg.nav_track_course_deg + intercept
            }
            LateralApMode::HoverPositionHold => tel.heading_true_deg,
        };
        let hdg_err_deg = wrap_pi((desired_hdg - tel.heading_true_deg).to_radians()).to_degrees();
        let target_bank_deg = if self.cfg.lateral_mode == LateralApMode::RollWingLeveler {
            0.0
        } else {
            (hdg_err_deg * 1.15).clamp(-25.0, 25.0)
        };
        let roll_err = target_bank_deg - tel.roll_deg;
        self.roll_i = (self.roll_i + roll_err * dt).clamp(-12.0, 12.0);
        let roll_rate = sim.state.omega_body_rps.x.to_degrees();
        out.aileron = (roll_err * 0.032 + self.roll_i * 0.008 - roll_rate * 0.016).clamp(-0.75, 0.75);

        // Vertical mode -> target pitch / vertical speed
        let alt_err_ft = self.cfg.target_altitude_ft - tel.altitude_msl_ft;
        let desired_vsi_fpm = match self.cfg.vertical_mode {
            VerticalApMode::PitchAttitudeHold => tel.vsi_fpm * 0.2,
            VerticalApMode::AltitudeHold => (alt_err_ft * 2.2).clamp(-1200.0, 1200.0),
            VerticalApMode::VerticalSpeed => self.cfg.target_vsi_fpm.clamp(-2500.0, 2500.0),
            VerticalApMode::FlightLevelChange => {
                let spd_err = tel.ias_kt - self.cfg.target_ias_kt;
                (spd_err * 45.0).clamp(-1800.0, 2200.0)
            }
            VerticalApMode::GlideslopeCapture => {
                let nom_vsi = -tel.ground_speed_kt.max(60.0) * 5.2;
                (nom_vsi - self.cfg.gs_deviation_dots * 240.0).clamp(-1400.0, 400.0)
            }
        };

        let vsi_err = desired_vsi_fpm - tel.vsi_fpm;
        self.pitch_i = (self.pitch_i + vsi_err * 0.001 * dt).clamp(-0.35, 0.35);
        let pitch_rate = sim.state.omega_body_rps.y.to_degrees();
        let mut elev = (vsi_err * 0.00055 + self.pitch_i * 0.08 - pitch_rate * 0.025)
            .clamp(-0.55, 0.55);

        // Envelope protection: prevent high-alpha stall or VNE overspeed
        if self.cfg.envelope_protection_on {
            if tel.alpha_deg > spec.aero.stall_alpha_deg - 2.0 {
                elev = elev.min(-0.15);
            }
            if tel.ias_kt > spec.limits.vno_kt - 5.0 {
                elev = elev.max(0.08);
            }
        }
        out.elevator = elev;

        // Auto-throttle or turn coordination yaw damper
        if self.cfg.auto_throttle_on && spec.propulsion.max_power_watts > 1.0 {
            let spd_err = self.cfg.target_ias_kt - tel.ias_kt;
            self.thr_i = (self.thr_i + spd_err * 0.01 * dt).clamp(-0.3, 0.3);
            out.throttle = (0.55 + spd_err * 0.022 + self.thr_i).clamp(0.15, 0.98);
        }
        if self.cfg.yaw_damper_on {
            let beta_corr = -tel.beta_deg * 0.035;
            let yaw_rate = sim.state.omega_body_rps.z;
            out.rudder = (beta_corr - yaw_rate * 0.38).clamp(-0.5, 0.5);
        }
        out
    }

    fn update_rotorcraft_ap(
        &mut self,
        _spec: &AircraftSpec,
        sim: &FlightSimulator,
        mut out: ControlInputs,
        dt: f64,
    ) -> ControlInputs {
        let tel: &SimTelemetry = &sim.last_telemetry;
        // Collective altitude hold
        let alt_err_ft = self.cfg.target_altitude_ft - tel.altitude_msl_ft;
        let desired_vsi = (alt_err_ft * 3.0).clamp(-700.0, 700.0);
        let vsi_err = desired_vsi - tel.vsi_fpm;
        self.coll_i = (self.coll_i + vsi_err * 0.0005 * dt).clamp(0.35, 0.78);
        out.collective = (self.coll_i + vsi_err * 0.00045).clamp(0.20, 0.92);

        // Hover velocity / position hold vs forward heading track
        if self.cfg.lateral_mode == LateralApMode::HoverPositionHold {
            let pos_err_n = self.cfg.hover_target_ned_m[0] - sim.state.pos_ned_m.x;
            let pos_err_e = self.cfg.hover_target_ned_m[1] - sim.state.pos_ned_m.y;
            let tgt_vn = (pos_err_n * 0.25).clamp(-6.0, 6.0);
            let tgt_ve = (pos_err_e * 0.25).clamp(-6.0, 6.0);
            let err_vn = tgt_vn - sim.state.vel_ned_mps.x;
            let err_ve = tgt_ve - sim.state.vel_ned_mps.y;
            let yaw_rad = tel.heading_true_deg.to_radians();
            let err_fwd = err_vn * yaw_rad.cos() + err_ve * yaw_rad.sin();
            let err_right = -err_vn * yaw_rad.sin() + err_ve * yaw_rad.cos();

            let des_pitch = (-err_fwd * 2.2).clamp(-8.0, 8.0);
            let des_roll = (err_right * 2.2).clamp(-8.0, 8.0);
            out.elevator = ((des_pitch - tel.pitch_deg) * 0.04 - sim.state.omega_body_rps.y * 0.28)
                .clamp(-0.5, 0.5);
            out.aileron = ((des_roll - tel.roll_deg) * 0.04 - sim.state.omega_body_rps.x * 0.28)
                .clamp(-0.5, 0.5);
        } else {
            let hdg_err = wrap_pi((self.cfg.target_heading_deg - tel.heading_true_deg).to_radians()).to_degrees();
            let des_roll = (hdg_err * 0.9).clamp(-18.0, 18.0);
            out.aileron = ((des_roll - tel.roll_deg) * 0.035 - sim.state.omega_body_rps.x * 0.25)
                .clamp(-0.5, 0.5);
            out.elevator = ((-2.0 - tel.pitch_deg) * 0.03 - sim.state.omega_body_rps.y * 0.25)
                .clamp(-0.5, 0.5);
        }

        let hdg_err = wrap_pi((self.cfg.target_heading_deg - tel.heading_true_deg).to_radians()).to_degrees();
        out.rudder = (hdg_err * 0.025 - sim.state.omega_body_rps.z * 0.4).clamp(-0.7, 0.7);
        out.rotor_governor = true;
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrimSolution {
    pub converged: bool,
    pub settled_ias_kt: f64,
    pub settled_alt_ft: f64,
    pub settled_vsi_fpm: f64,
    pub pitch_deg: f64,
    pub elevator_trim: f64,
    pub throttle_trim: f64,
}

/// Solves a 12-second closed-loop level cruise trim condition at `(alt_msl_m, target_ias_kt)`.
pub fn solve_steady_trim(
    sim: &mut FlightSimulator,
    target_alt_msl_m: f64,
    target_ias_kt: f64,
) -> TrimSolution {
    let atm = sim.atmosphere.sample(target_alt_msl_m);
    let tas_mps = atm.eas_to_tas(target_ias_kt * 0.514444);
    sim.place_in_flight(0.0, 0.0, target_alt_msl_m, 360.0, 2.0, 0.0, tas_mps, false);
    let terrain = crate::state::FlatTerrain { elevation_m: 0.0 };

    let mut ap = DigitalAutopilot::default();
    ap.cfg.master_engaged = true;
    ap.cfg.auto_throttle_on = true;
    ap.cfg.lateral_mode = LateralApMode::HeadingSelect;
    ap.cfg.vertical_mode = VerticalApMode::AltitudeHold;
    ap.cfg.target_heading_deg = 360.0;
    ap.cfg.target_altitude_ft = target_alt_msl_m * 3.28084;
    ap.cfg.target_ias_kt = target_ias_kt;

    let mut inp = ControlInputs {
        gear_down: false,
        throttle: 0.65,
        collective: 0.55,
        ..Default::default()
    };
    let _ = sim.step_fixed(&inp, &terrain);
    for _ in 0..(120 * 12) {
        inp = ap.update_controls(&sim.spec, sim, &inp, FIXED_SIM_DT);
        let _ = sim.step_fixed(&inp, &terrain);
    }

    let t = &sim.last_telemetry;
    TrimSolution {
        converged: (t.altitude_msl_ft - ap.cfg.target_altitude_ft).abs() < 60.0
            && t.vsi_fpm.abs() < 180.0
            && t.roll_deg.abs() < 2.0,
        settled_ias_kt: t.ias_kt,
        settled_alt_ft: t.altitude_msl_ft,
        settled_vsi_fpm: t.vsi_fpm,
        pitch_deg: t.pitch_deg,
        elevator_trim: inp.elevator,
        throttle_trim: inp.throttle,
    }
}
