//! Blade Element Momentum Theory (BEMT) rotorcraft physics, VRS, and autorotation.

use crate::state::{ControlInputs, RigidBodyState, SimProfile};
use wd_aircraft::AircraftSpec;
use wd_math::{AtmosphereSample, DVec3, MPS_TO_KT, PI, RAD_TO_DEG};

pub struct RotorcraftForces {
    pub force_body_n: DVec3,
    pub moment_body_nm: DVec3,
    pub rotor_torque_net_nm: f64,
    pub rotor_rpm_dot: f64,
    pub tas_mps: f64,
    pub eas_mps: f64,
    pub alpha_deg: f64,
    pub beta_deg: f64,
    pub rotor_thrust_n: f64,
    pub fuel_flow_kgps: f64,
    pub vrs_warning: bool,
    pub low_rotor_rpm_warning: bool,
    pub overspeed_warning: bool,
    pub in_autorotation: bool,
}

/// Evaluates BEMT main rotor thrust, cyclic tip-path-plane tilt, tail rotor anti-torque,
/// Vortex Ring State (VRS) boundary, and true autorotation energy exchange.
pub fn evaluate_rotorcraft(
    spec: &AircraftSpec,
    state: &RigidBodyState,
    inputs: &ControlInputs,
    profile: SimProfile,
    atm: &AtmosphereSample,
    wind_ned: DVec3,
    turb_omega_body: DVec3,
    agl_m: f64,
) -> RotorcraftForces {
    let rotor = spec.rotor.as_ref().expect("rotorcraft must define RotorSpec");
    let vel_air_ned = state.vel_ned_mps - wind_ned;
    let v_body = state.attitude.rotate_world_to_body(vel_air_ned);
    let tas_mps = v_body.length();
    let eas_mps = atm.tas_to_eas(tas_mps);

    let alpha_deg = if tas_mps > 1.5 {
        (v_body.z.atan2(v_body.x.abs().max(0.5)) * RAD_TO_DEG).clamp(-45.0, 45.0)
    } else {
        0.0
    };
    let beta_deg = if tas_mps > 1.5 {
        (v_body.y / tas_mps).clamp(-0.98, 0.98).asin() * RAD_TO_DEG
    } else {
        0.0
    };

    let r = rotor.main_rotor_radius_m;
    let disk_area = PI * r * r;
    let omega = (state.rotor_rpm * 2.0 * PI / 60.0).max(5.0);
    let v_tip = omega * r;
    let solidity = (rotor.blade_count as f64 * rotor.blade_chord_m) / (PI * r);

    // Collective pitch angle in radians
    let theta_col_deg = rotor.collective_min_deg
        + inputs.collective * (rotor.collective_max_deg - rotor.collective_min_deg);
    let theta_col = theta_col_deg.to_radians();

    // Forward airspeed in rotor disk plane and climb/descent through disk
    let v_horiz = (v_body.x * v_body.x + v_body.y * v_body.y).sqrt();
    let v_climb = -v_body.z; // positive up through disk

    // Hover reference induced velocity v_h for nominal weight
    let weight_nom = spec.mass.empty_mass_kg + spec.mass.default_payload_kg;
    let v_h = ((weight_nom * 9.80665) / (2.0 * atm.density_kgm3 * disk_area)).sqrt();

    // Solve Glauert momentum-blade-element inflow lambda_i iteratively (4 fixed-point iterations)
    let mu = (v_horiz / v_tip).min(0.45);
    let lambda_c = v_climb / v_tip;
    let mut lambda_i = (v_h / v_tip).max(0.02);
    for _ in 0..4 {
        let ct_est = 0.5
            * solidity
            * rotor.blade_lift_slope
            * ((theta_col / 3.0) * (1.0 + 1.5 * mu * mu) - 0.5 * (lambda_c + lambda_i));
        let total_inflow = (lambda_c + lambda_i).hypot(mu).max(0.025);
        let lambda_i_new = ct_est.max(0.0) / (2.0 * total_inflow);
        lambda_i = 0.5 * lambda_i + 0.5 * lambda_i_new;
    }

    // In-Ground-Effect (IGE) thrust boost within 1.5 rotor diameters AGL
    let z_ge = agl_m.max(0.6);
    let ige_denom = (1.0 - (r / (4.0 * z_ge)).powi(2)).max(0.62);
    let ige_factor = (1.0 / ige_denom).min(1.26);

    // Effective Translational Lift (ETL) boost around 15-25 kt
    let etl_factor = 1.0 + 0.12 * (v_horiz / 11.0).clamp(0.0, 1.0);

    // Vortex Ring State (VRS) check: low horizontal airspeed + rapid descent
    let sink_rate_mps = -v_climb; // positive descending
    let vrs_active = !state.on_ground
        && v_horiz < 9.5
        && sink_rate_mps > rotor.vrs_descent_threshold_mps
        && sink_rate_mps < 14.0;
    let vrs_penalty = if vrs_active {
        let depth = ((sink_rate_mps - rotor.vrs_descent_threshold_mps) / 4.5).clamp(0.0, 1.0);
        1.0 - 0.34 * depth
    } else {
        1.0
    };

    // Final thrust coefficient and thrust magnitude
    let ct = (0.5
        * solidity
        * rotor.blade_lift_slope
        * ((theta_col / 3.0) * (1.0 + 1.5 * mu * mu) - 0.5 * (lambda_c + lambda_i)))
    .clamp(-0.002, 0.024);

    let thrust_raw = ct * atm.density_kgm3 * disk_area * v_tip * v_tip;
    let rotor_thrust_n = (thrust_raw * ige_factor * etl_factor * vrs_penalty).max(0.0);

    // Cyclic flapping tilt (a1 longitudinal nose/aft, b1 lateral roll)
    let euler = state.attitude.to_euler();
    let mut cyc_lat = inputs.aileron;
    let mut cyc_lon = inputs.elevator;
    let mut pedal = inputs.rudder;

    // Assisted profile & optional SAS attitude/rate damping
    if profile == SimProfile::Assisted {
        let sas_gain = if rotor.has_sas_channel { 1.0 } else { 0.65 };
        cyc_lat += (-0.42 * state.omega_body_rps.x - 0.35 * euler.roll) * sas_gain;
        cyc_lon += (-0.48 * state.omega_body_rps.y - 0.35 * euler.pitch) * sas_gain;
        pedal += (-0.45 * state.omega_body_rps.z) * sas_gain;
        if euler.roll.abs() > 0.65 {
            cyc_lat -= 0.6 * (euler.roll - 0.65_f64.copysign(euler.roll));
        }
        if euler.pitch.abs() > 0.45 {
            cyc_lon -= 0.6 * (euler.pitch - 0.45_f64.copysign(euler.pitch));
        }
    }
    cyc_lat = cyc_lat.clamp(-1.0, 1.0);
    cyc_lon = cyc_lon.clamp(-1.0, 1.0);
    pedal = pedal.clamp(-1.0, 1.0);

    let max_tilt = rotor.max_cyclic_tilt_deg.to_radians();
    // Positive elevator (aft cyclic) tilts thrust backward (-X? Wait: nose up -> aft stick tilts disk aft -> positive pitch moment +M).
    // Let's map: cyc_lon > 0 (stick aft / pitch up) -> tilts disk back (+a1 -> -X thrust component and +M pitch-up moment)
    // cyc_lat > 0 (stick right / roll right) -> tilts disk right (+b1 -> +Y thrust component and +L roll-right moment)
    let tilt_lon = -cyc_lon * max_tilt; // negative = backward tilt when pulling aft stick? Wait: if tilt_lon > 0 means forward tilt: pulling stick aft gives tilt_lon < 0 -> thrust has negative X (braking) and positive pitch moment!
    let tilt_lat = cyc_lat * max_tilt;

    let f_rotor_body = DVec3::new(
        rotor_thrust_n * tilt_lon.sin(),
        rotor_thrust_n * tilt_lat.sin(),
        -rotor_thrust_n * (tilt_lon.cos() * tilt_lat.cos()),
    );

    // Hub flapping moment + mast offset moment r_mast x F_rotor
    let mast_moment = rotor.mast_offset_m.cross(f_rotor_body);
    let hub_moment = DVec3::new(
        cyc_lat * rotor.flapping_stiffness_nm_rad * max_tilt * 3.8,
        cyc_lon * rotor.flapping_stiffness_nm_rad * max_tilt * 3.8,
        0.0,
    );

    // Main rotor aerodynamic drag torque: profile power + induced power.
    // In windmill-brake descent (autorotation, lambda_c < -0.01), upward flow through
    // the inner disk drives the rotor (Glauert empirical windmill-brake inflow correction).
    let cq_profile = (solidity * rotor.blade_cd0 / 8.0) * (1.0 + 4.65 * mu * mu);
    let inflow_eff = if lambda_c < -0.01 {
        lambda_c + 0.42 * lambda_i
    } else {
        lambda_c + lambda_i
    };
    let cq_induced = ct * inflow_eff;
    let q_aero_nm = (cq_profile + cq_induced) * atm.density_kgm3 * disk_area * v_tip * v_tip * r;

    // Engine shaft torque with governor or manual throttle
    let has_fuel = state.total_fuel_kg() > 0.05;
    let engine_active = inputs.engine_running_cmd && inputs.mixture > 0.1 && has_fuel;
    let sigma_lapse = atm.sigma.powf(spec.propulsion.altitude_lapse_exp);
    let max_power_avail = spec.propulsion.max_power_watts * sigma_lapse;

    let (q_engine_nm, fuel_flow_kgps) = if !engine_active {
        (0.0, 0.0)
    } else {
        let rpm_err = rotor.nominal_rpm - state.rotor_rpm;
        let throttle_eff = if inputs.rotor_governor {
            (0.42 + 0.58 * inputs.collective + 0.025 * rpm_err).clamp(0.08, 1.0) * inputs.throttle.max(0.25)
        } else {
            inputs.throttle.clamp(0.0, 1.0)
        };
        let power_w = max_power_avail * throttle_eff * state.engine_spool.max(0.15);
        let q = power_w / omega;
        let ff = spec.propulsion.max_fuel_flow_kgps * (0.14 + 0.86 * throttle_eff) * sigma_lapse.sqrt();
        (q, ff)
    };

    // Rotor RPM acceleration: I_r * dOmega/dt = Q_engine - Q_aero
    let rotor_torque_net_nm = q_engine_nm - q_aero_nm;
    let omega_dot = rotor_torque_net_nm / rotor.rotor_inertia_kgm2;
    let rotor_rpm_dot = omega_dot * 60.0 / (2.0 * PI);

    // Tail rotor anti-torque & yaw authority
    let req_anti_torque_f = q_aero_nm / rotor.tail_rotor_arm_m;
    let yaw_damp = -state.omega_body_rps.z * 0.45;
    let pedal_authority = pedal * rotor.tail_rotor_max_thrust_n * 0.65;
    let anti_torque_err = if profile == SimProfile::Assisted {
        // Assisted pedal trim holds heading cleanly unless pilot commands pedal
        pedal_authority + yaw_damp * rotor.tail_rotor_max_thrust_n * 0.35
    } else {
        // Advanced mode requires right/left pedal compensation for collective torque changes
        (q_engine_nm - q_aero_nm * 0.0) / rotor.tail_rotor_arm_m * 0.15
            + pedal_authority
            - (req_anti_torque_f * 0.15)
            + yaw_damp * rotor.tail_rotor_max_thrust_n * 0.25
    };
    let yaw_moment_nm = anti_torque_err.clamp(-rotor.tail_rotor_max_thrust_n, rotor.tail_rotor_max_thrust_n)
        * rotor.tail_rotor_arm_m
        * 0.28;

    // Fuselage parasitic drag + aerodynamic damping + vertical fin weathercock stability
    let qbar = atm.dynamic_pressure(tas_mps);
    let drag_flat_plate = spec.aero.wing_area_m2 * 0.72;
    let f_drag_body = if tas_mps > 0.5 {
        -v_body.normalized() * (qbar * drag_flat_plate)
    } else {
        DVec3::ZERO
    };

    let omega_eff = state.omega_body_rps + turb_omega_body;
    let body_damping = DVec3::new(
        spec.aero.cl_p * omega_eff.x * 420.0,
        spec.aero.cm_q * omega_eff.y * 540.0,
        spec.aero.cn_r * omega_eff.z * 480.0 + qbar * spec.aero.cn_beta * beta_deg.to_radians() * 680.0,
    );

    // VRS shudder torque disturbance
    let vrs_shudder = if vrs_active {
        DVec3::new(
            (state.sim_time_s * 17.0).sin() * 480.0,
            (state.sim_time_s * 13.0).cos() * 420.0,
            0.0,
        )
    } else {
        DVec3::ZERO
    };

    let force_body = f_rotor_body + f_drag_body;
    let moment_body = mast_moment
        + hub_moment
        + body_damping
        + vrs_shudder
        + DVec3::new(0.0, 0.0, yaw_moment_nm);

    let in_autorotation = !state.on_ground && (!engine_active || inputs.throttle < 0.05) && sink_rate_mps > 1.5;
    let low_rotor_rpm_warning = state.rotor_rpm < rotor.min_autorot_rpm * 1.03;
    let overspeed_warning = (eas_mps * MPS_TO_KT) > spec.limits.vne_kt || state.rotor_rpm > rotor.max_overspeed_rpm;

    RotorcraftForces {
        force_body_n: force_body,
        moment_body_nm: moment_body,
        rotor_torque_net_nm,
        rotor_rpm_dot,
        tas_mps,
        eas_mps,
        alpha_deg,
        beta_deg,
        rotor_thrust_n,
        fuel_flow_kgps,
        vrs_warning: vrs_active,
        low_rotor_rpm_warning,
        overspeed_warning,
        in_autorotation,
    }
}
