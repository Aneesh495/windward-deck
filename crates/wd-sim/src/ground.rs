//! Multi-point spring-damper landing gear and helicopter skid ground contact physics.

use crate::state::{CrashReason, GearContactTelemetry, RigidBodyState, TerrainSurfaceQuery};
use wd_aircraft::AircraftSpec;
use wd_math::{DVec3, GRAVITY_MPS2};

pub struct GroundContactResult {
    pub force_ned_n: DVec3,
    pub moment_body_nm: DVec3,
    pub any_on_ground: bool,
    pub on_prepared_surface: bool,
    pub gear_contacts: Vec<GearContactTelemetry>,
    pub crash: CrashReason,
}

/// Evaluates normal spring-damper, rolling/braking friction, steering, and structural contact limits.
pub fn evaluate_ground_contact(
    spec: &AircraftSpec,
    state: &RigidBodyState,
    terrain: &dyn TerrainSurfaceQuery,
    steering_cmd: f64,
    brake_left: f64,
    brake_right: f64,
    parking_brake: bool,
    total_mass_kg: f64,
) -> GroundContactResult {
    let mut total_force_ned = DVec3::ZERO;
    let mut total_moment_body = DVec3::ZERO;
    let mut any_on_ground = false;
    let mut all_prepared = true;
    let mut contacts = Vec::with_capacity(spec.gear.points.len());
    let mut crash = state.crash;

    let euler = state.attitude.to_euler();
    let gear_retracted = spec.aero.has_retractable_gear && state.gear_actual < 0.5;
    let center_sample = terrain.sample_ned(state.pos_ned_m.x, state.pos_ned_m.y);
    let center_agl = -state.pos_ned_m.z - center_sample.elevation_m;

    // Check inverted or belly impact when landing gear is retracted or aircraft flips
    if center_agl <= 0.45 && (euler.roll.abs() > 1.35 || euler.pitch.abs() > 1.25) {
        crash = CrashReason::TerrainCollision;
    } else if center_agl <= 0.25 && gear_retracted && spec.gear.points.iter().any(|p| !p.is_skid) {
        crash = CrashReason::GearUpGroundImpact;
    }

    // Apply gear forces if extended (or if aircraft has skids / fixed gear)
    let gear_scale = if spec.aero.has_retractable_gear {
        state.gear_actual.clamp(0.0, 1.0)
    } else {
        1.0
    };

    for gp in &spec.gear.points {
        // Effective contact point moves up when gear retracts
        let mut pt_body = gp.pos_body_m;
        if spec.aero.has_retractable_gear {
            pt_body.z *= 0.25 + 0.75 * gear_scale;
        }
        let offset_ned = state.attitude.rotate_body_to_world(pt_body);
        let world_pt = state.pos_ned_m + offset_ned;
        let sample = terrain.sample_ned(world_pt.x, world_pt.y);
        let pt_alt_m = -world_pt.z;
        let penetration = (sample.elevation_m - pt_alt_m).max(0.0);

        if penetration > 0.0 && gear_scale > 0.4 {
            any_on_ground = true;
            if !sample.on_prepared_surface {
                all_prepared = false;
            }
            if sample.is_water && !gp.is_skid {
                // Non-amphibious aircraft touching water deeply
                if penetration > 0.45 {
                    crash = CrashReason::TerrainCollision;
                }
            }

            let vel_pt_ned =
                state.vel_ned_mps + state.attitude.rotate_body_to_world(state.omega_body_rps.cross(pt_body));
            // `normal_ned` already points out of the terrain (negative NED Z is up).
            let n_up = sample.normal_ned.normalized();
            let comp_rate = -vel_pt_ned.dot(n_up);

            if !state.on_ground && comp_rate > spec.gear.max_touchdown_sink_mps * 1.6 {
                crash = CrashReason::HardLanding;
            }

            let clamped_pen = penetration.min(gp.strut_travel_m * 2.2);
            let f_spring = gp.spring_n_per_m * clamped_pen;
            let f_damper = gp.damper_ns_per_m * comp_rate;
            // Extra hard-stop stiffness if compressed beyond nominal strut travel
            let f_stop = if penetration > gp.strut_travel_m {
                gp.spring_n_per_m * 3.5 * (penetration - gp.strut_travel_m)
            } else {
                0.0
            };
            let f_normal = (f_spring + f_damper + f_stop).max(0.0).min(total_mass_kg * GRAVITY_MPS2 * 6.5);
            let fn_ned = n_up * f_normal;

            // Project contact velocity into tangent plane & wheel axes
            let v_tangent_ned = vel_pt_ned - n_up * vel_pt_ned.dot(n_up);
            let v_body = state.attitude.rotate_world_to_body(v_tangent_ned);

            let steer_angle = if gp.steerable {
                steering_cmd * gp.max_steering_deg.to_radians()
            } else {
                0.0
            };
            let (ss, cs) = steer_angle.sin_cos();
            let v_wheel_fwd = v_body.x * cs + v_body.y * ss;
            let v_wheel_lat = -v_body.x * ss + v_body.y * cs;

            let brake_cmd = if parking_brake {
                1.0
            } else if gp.pos_body_m.y < -0.1 {
                brake_left
            } else if gp.pos_body_m.y > 0.1 {
                brake_right
            } else {
                0.0
            };

            let mu_long = (gp.rolling_mu + (gp.braking_mu - gp.rolling_mu) * brake_cmd) * sample.friction_scale;
            let mu_lat = gp.lateral_mu * sample.friction_scale;

            // Smooth regularized Coulomb friction around zero speed to prevent jitter at rest
            let f_long_wheel = -f_normal * mu_long * (v_wheel_fwd / 0.45).tanh();
            let f_lat_wheel = -f_normal * mu_lat * (v_wheel_lat / 0.35).tanh();

            let f_fric_body = DVec3::new(
                f_long_wheel * cs - f_lat_wheel * ss,
                f_long_wheel * ss + f_lat_wheel * cs,
                0.0,
            );
            let f_fric_ned = state.attitude.rotate_body_to_world(f_fric_body);
            let f_pt_ned = fn_ned + f_fric_ned;
            let f_pt_body = state.attitude.rotate_world_to_body(f_pt_ned);

            total_force_ned += f_pt_ned;
            total_moment_body += pt_body.cross(f_pt_body);

            contacts.push(GearContactTelemetry {
                name: gp.name.clone(),
                compression_m: penetration,
                normal_force_n: f_normal,
                on_ground: true,
            });
        } else {
            contacts.push(GearContactTelemetry {
                name: gp.name.clone(),
                compression_m: 0.0,
                normal_force_n: 0.0,
                on_ground: false,
            });
        }
    }

    GroundContactResult {
        force_ned_n: total_force_ned,
        moment_body_nm: total_moment_body,
        any_on_ground,
        on_prepared_surface: any_on_ground && all_prepared,
        gear_contacts: contacts,
        crash,
    }
}
