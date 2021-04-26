//! Fixed-wing aerodynamics, stability derivatives, ground effect, and propulsion models.

use crate::state::{ControlInputs, RigidBodyState, SimProfile};
use wd_aircraft::{AircraftSpec, EngineKind};
use wd_math::{AtmosphereSample, DVec3, RAD_TO_DEG};

pub struct FixedWingForces {
    pub force_body_n: DVec3,
    pub moment_body_nm: DVec3,
    pub tas_mps: f64,
    pub eas_mps: f64,
    pub mach: f64,
    pub alpha_deg: f64,
    pub beta_deg: f64,
    pub thrust_n: f64,
    pub fuel_flow_kgps: f64,
    pub prop_rpm_target: f64,
    pub stall_warning: bool,
    pub overspeed_warning: bool,
}

pub fn evaluate_fixed_wing(
    spec: &AircraftSpec,
    state: &RigidBodyState,
    inputs: &ControlInputs,
    profile: SimProfile,
    atm: &AtmosphereSample,
    wind_ned: DVec3,
    turb_omega_body: DVec3,
    agl_m: f64,
) -> FixedWingForces {
    let vel_air_ned = state.vel_ned_mps - wind_ned;
    let v_body = state.attitude.rotate_world_to_body(vel_air_ned);
    let tas_mps = v_body.length();
    let eas_mps = atm.tas_to_eas(tas_mps);
    let mach = atm.mach(tas_mps);
    let qbar = atm.dynamic_pressure(tas_mps);

    // Angle of attack (alpha) and sideslip (beta) in degrees
    let alpha_rad = if tas_mps > 1.5 {
        v_body.z.atan2(v_body.x.max(0.5))
    } else {
        0.0
    };
    let beta_rad = if tas_mps > 1.5 {
        (v_body.y / tas_mps).clamp(-0.98, 0.98).asin()
    } else {
        0.0
    };
    let alpha_deg = (alpha_rad * RAD_TO_DEG).clamp(-35.0, 45.0);
    let beta_deg = beta_rad * RAD_TO_DEG;

    let aero = &spec.aero;
    let cl = aero.cl_alpha_flap.eval(alpha_deg, state.flaps_actual);
    let mut cd = aero.cd_alpha_flap.eval(alpha_deg, state.flaps_actual);
    let cm = aero.cm_alpha.eval(alpha_deg);

    // Ground effect below 1 wingspan AGL: increases lift and reduces induced drag
    let ge_ratio = (agl_m / aero.wing_span_m).clamp(0.0, 1.0);
    let ge_factor = (1.0 - ge_ratio).powi(2);
    let mut cl = cl * (1.0 + aero.ground_effect_lift_boost * ge_factor);
    let induced_k_eff = aero.induced_drag_k * (1.0 - 0.38 * ge_factor);

    // Spoilers / airbrakes (glider and regional jet)
    cl += aero.spoiler_lift_delta_cl * state.spoilers_actual;
    cd += aero.spoiler_drag_delta_cd * state.spoilers_actual;

    // Retractable landing gear drag
    if aero.has_retractable_gear {
        cd += aero.gear_drag_delta_cd * state.gear_actual;
    }

    // Induced drag + transonic wave drag rise
    let cd_induced = induced_k_eff * cl * cl;
    let cd_wave = if mach > aero.mach_crit {
        let dm = mach - aero.mach_crit;
        2.2 * dm * dm
    } else {
        0.0
    };
    let cd_total = cd + cd_induced + cd_wave;

    // Lift & Drag in wind axes converted to body FRD
    let lift_n = qbar * aero.wing_area_m2 * cl;
    let drag_n = qbar * aero.wing_area_m2 * cd_total;
    let (sa, ca) = alpha_rad.sin_cos();

    // Body X = forward, Z = down
    let fx_aero = -drag_n * ca + lift_n * sa;
    let fz_aero = -drag_n * sa - lift_n * ca;

    // Side force from sideslip and rudder
    let cy = aero.cy_beta * beta_rad + 0.08 * inputs.rudder;
    let fy_aero = qbar * aero.wing_area_m2 * cy;

    // Effective pilot controls + trim + optional Assisted-mode stability & turn coordination
    let euler = state.attitude.to_euler();
    let mut aileron = (inputs.aileron + 0.35 * inputs.trim_roll).clamp(-1.0, 1.0);
    let mut elevator = (inputs.elevator + 0.65 * inputs.trim_pitch).clamp(-1.0, 1.0);
    let mut rudder = (inputs.rudder + 0.35 * inputs.trim_yaw).clamp(-1.0, 1.0);

    if profile == SimProfile::Assisted && !state.on_ground {
        // Gentle bank/pitch envelope cues + automatic turn coordination
        if euler.roll.abs() > 0.72 {
            aileron -= 0.45 * (euler.roll - 0.72_f64.copysign(euler.roll));
        }
        if euler.pitch > 0.38 {
            elevator -= 0.55 * (euler.pitch - 0.38);
        } else if euler.pitch < -0.35 {
            elevator -= 0.55 * (euler.pitch + 0.35);
        }
        rudder += (1.2 * beta_rad + 0.18 * aileron).clamp(-0.35, 0.35);
    }

    // Angular rate non-dimensionalizing factors
    let v_ref = tas_mps.max(12.0);
    let p_hat = (state.omega_body_rps.x + turb_omega_body.x) * aero.wing_span_m / (2.0 * v_ref);
    let q_hat = (state.omega_body_rps.y + turb_omega_body.y) * aero.mean_chord_m / (2.0 * v_ref);
    let r_hat = (state.omega_body_rps.z + turb_omega_body.z) * aero.wing_span_m / (2.0 * v_ref);

    let q_s_b = qbar * aero.wing_area_m2 * aero.wing_span_m;
    let q_s_c = qbar * aero.wing_area_m2 * aero.mean_chord_m;

    // Propulsion model
    let has_fuel = state.total_fuel_kg() > 0.05 || spec.propulsion.kind == EngineKind::UnpoweredGlider;
    let engine_active = inputs.engine_running_cmd && inputs.mixture > 0.1 && has_fuel;

    let (thrust_n, fuel_flow_kgps, prop_rpm_target) = if !engine_active {
        // Glider aerotow / winch launch support when tow line is attached
        if spec.propulsion.kind == EngineKind::UnpoweredGlider && inputs.tow_connected {
            let tow_force = if tas_mps < 42.0 { 2_100.0 } else { 950.0 };
            (tow_force, 0.0, 0.0)
        } else {
            (0.0, 0.0, if tas_mps > 15.0 { 650.0 } else { 0.0 })
        }
    } else {
        let spool = state.engine_spool;
        let sigma_lapse = atm.sigma.powf(spec.propulsion.altitude_lapse_exp);
        match spec.propulsion.kind {
            EngineKind::PistonProp => {
                let power_avail = spec.propulsion.max_power_watts * spool * sigma_lapse;
                let static_cap = spec.propulsion.max_static_thrust_n * spool * sigma_lapse;
                let v_eff = tas_mps.max(12.0);
                let prop_thrust = (power_avail * spec.propulsion.prop_efficiency_nominal / v_eff)
                    .min(static_cap);
                let ff = spec.propulsion.max_fuel_flow_kgps * (0.12 + 0.88 * spool) * sigma_lapse.sqrt();
                let rpm = 700.0 + 1950.0 * spool * (0.75 + 0.25 * inputs.prop_lever);
                (prop_thrust, ff, rpm)
            }
            EngineKind::Turboprop => {
                if inputs.throttle < -0.02 && spec.propulsion.has_reverse_thrust && state.on_ground {
                    let rev = -spec.propulsion.max_static_thrust_n * 0.42 * (-inputs.throttle / 0.35);
                    let ff = spec.propulsion.max_fuel_flow_kgps * 0.35;
                    (rev, ff, 1750.0)
                } else {
                    let power_avail = spec.propulsion.max_power_watts * spool * sigma_lapse;
                    let static_cap = spec.propulsion.max_static_thrust_n * spool * sigma_lapse;
                    let v_eff = tas_mps.max(16.0);
                    let prop_thrust = (power_avail * spec.propulsion.prop_efficiency_nominal / v_eff)
                        .min(static_cap);
                    let ff = spec.propulsion.max_fuel_flow_kgps * (0.16 + 0.84 * spool) * sigma_lapse;
                    let rpm = 1200.0 + 800.0 * inputs.prop_lever + 120.0 * spool;
                    (prop_thrust, ff, rpm)
                }
            }
            EngineKind::Turbofan => {
                if inputs.throttle < -0.02 && spec.propulsion.has_reverse_thrust && state.on_ground {
                    let rev = -spec.propulsion.max_static_thrust_n * 0.32 * (-inputs.throttle / 0.35);
                    let ff = spec.propulsion.max_fuel_flow_kgps * 0.40;
                    (rev, ff, 0.0)
                } else {
                    let ram_factor = 1.0 - 0.18 * mach.min(0.85) + 0.12 * mach * mach;
                    let t = spec.propulsion.max_static_thrust_n * spool * sigma_lapse * ram_factor;
                    let ff = spec.propulsion.max_fuel_flow_kgps * (0.08 + 0.92 * spool) * sigma_lapse;
                    (t, ff, 0.0)
                }
            }
            EngineKind::UnpoweredGlider => (0.0, 0.0, 0.0),
            EngineKind::PistonRotor | EngineKind::TurboshaftRotor => (0.0, 0.0, 0.0),
        }
    };

    // Propeller slipstream dynamic pressure over tail surfaces for single-engine tractor props
    let tail_q_scale = if matches!(spec.propulsion.kind, EngineKind::PistonProp | EngineKind::Turboprop)
        && thrust_n > 0.0
    {
        let prop_area = std::f64::consts::PI * (0.5 * spec.propulsion.prop_diameter_m).powi(2);
        let dv2 = (2.0 * thrust_n / (atm.density_kgm3 * prop_area.max(0.5))).max(0.0);
        let q_slip = 0.5 * atm.density_kgm3 * (tas_mps * tas_mps + 0.65 * dv2);
        (q_slip / qbar.max(15.0)).clamp(1.0, 2.8)
    } else {
        1.0
    };

    // Roll, Pitch, Yaw aerodynamic moments
    // Positive aileron -> right wing down (+L); positive elevator -> nose up (+M); positive rudder -> nose right (+N)
    let cl_mom = aero.cl_beta * beta_rad
        + aero.cl_p * p_hat
        + 0.06 * r_hat
        + aero.cl_da * aileron * 0.42;
    let cm_mom = cm + aero.cm_q * q_hat + aero.cm_de * (-elevator) * 0.52 * tail_q_scale;
    let cn_mom = aero.cn_beta * beta_rad
        + aero.cn_r * r_hat
        + (-0.015 * aileron) // adverse yaw
        + aero.cn_dr * (-rudder) * 0.48 * tail_q_scale;

    let mut moment_body = DVec3::new(q_s_b * cl_mom, q_s_c * cm_mom, q_s_b * cn_mom);

    // P-factor & engine torque reaction in Advanced mode (and softened in Assisted mode)
    if spec.propulsion.torque_reaction_factor > 0.0 && thrust_n > 0.0 {
        let scale = if profile == SimProfile::Advanced { 1.0 } else { 0.35 };
        let roll_torque = -thrust_n * 0.14 * spec.propulsion.torque_reaction_factor * scale;
        let p_factor_yaw = -thrust_n * 0.09 * spec.propulsion.torque_reaction_factor * (0.2 + alpha_rad.max(0.0)) * scale;
        moment_body.x += roll_torque;
        moment_body.z += p_factor_yaw;
    }

    let force_body = DVec3::new(fx_aero + thrust_n, fy_aero, fz_aero);

    let eas_kt = eas_mps * wd_math::MPS_TO_KT;
    let stall_warning = !state.on_ground
        && tas_mps > 8.0
        && (alpha_deg >= aero.stall_alpha_deg - 1.5 || eas_kt < spec.limits.vs1_kt * 0.95);
    let overspeed_warning = eas_kt > spec.limits.vne_kt;

    FixedWingForces {
        force_body_n: force_body,
        moment_body_nm: moment_body,
        tas_mps,
        eas_mps,
        mach,
        alpha_deg,
        beta_deg,
        thrust_n,
        fuel_flow_kgps,
        prop_rpm_target,
        stall_warning,
        overspeed_warning,
    }
}
