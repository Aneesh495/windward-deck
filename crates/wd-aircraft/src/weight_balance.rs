//! Weight, balance, CG station-arm envelope, and density-altitude performance planner.

use crate::schema::{AircraftFamily, AircraftSpec, EngineKind};
use serde::{Deserialize, Serialize};
use wd_math::AtmosphereSample;

/// Loading station in longitudinal (x forward from datum, m) and lateral (y right, m) coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadingStation {
    pub id: String,
    pub label: String,
    pub arm_longitudinal_m: f64,
    pub arm_lateral_m: f64,
    pub default_mass_kg: f64,
    pub max_mass_kg: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CgLimits {
    pub max_ramp_mass_kg: f64,
    pub max_takeoff_mass_kg: f64,
    pub max_landing_mass_kg: f64,
    pub max_zero_fuel_mass_kg: f64,
    /// Longitudinal MAC / datum limits (forward negative/lesser, aft greater).
    pub fwd_cg_limit_m: f64,
    pub aft_cg_limit_m: f64,
    pub max_lateral_cg_offset_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WeightBalanceManifest {
    pub aircraft_id: String,
    pub empty_arm_m: f64,
    pub fuel_arm_long_m: f64,
    pub fuel_arm_lat_left_m: f64,
    pub fuel_arm_lat_right_m: f64,
    pub aux_fuel_arm_long_m: f64,
    pub stations: Vec<LoadingStation>,
    pub limits: CgLimits,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WeightBalanceEvaluation {
    pub total_mass_kg: f64,
    pub zero_fuel_mass_kg: f64,
    pub fuel_mass_kg: f64,
    pub cg_longitudinal_m: f64,
    pub cg_lateral_m: f64,
    pub cg_percent_mac: f64,
    pub within_mass_limits: bool,
    pub within_cg_envelope: bool,
    pub flight_legal: bool,
    pub alerts: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PerformanceCard {
    pub density_altitude_ft: f64,
    pub aircraft_mass_kg: f64,
    pub vr_corrected_kt: f64,
    pub vx_corrected_kt: f64,
    pub vy_corrected_kt: f64,
    pub approach_vref_kt: f64,
    pub takeoff_ground_roll_m: f64,
    pub takeoff_50ft_distance_m: f64,
    pub landing_ground_roll_m: f64,
    pub estimated_roc_fpm: f64,
    pub hover_ige_margin_pct: Option<f64>,
    pub hover_oge_margin_pct: Option<f64>,
}

impl WeightBalanceManifest {
    pub fn default_for_aircraft(spec: &AircraftSpec) -> Self {
        let mtow = spec.mass.max_takeoff_mass_kg;
        let payload = spec.mass.default_payload_kg;
        let fuel_cap = spec.fuel.total_capacity_kg();
        let zfw_max = (mtow - fuel_cap * 0.25).max(spec.mass.empty_mass_kg + payload * 1.15);

        let (stations, fwd_lim, aft_lim, lat_lim, empty_arm, fuel_long, lat_tank) = match spec.family {
            AircraftFamily::Trainer => (
                vec![
                    station("pilot", "Front Left Pilot", -0.25, -0.28, (payload * 0.55).min(95.0), 120.0),
                    station("copilot", "Front Right Passenger", -0.25, 0.28, (payload * 0.45).min(85.0), 120.0),
                    station("rear_pax", "Rear Cabin Seats", -1.15, 0.0, 0.0, 160.0),
                    station("baggage", "Baggage Bay", -1.85, 0.0, 0.0, 54.0),
                ],
                -0.38,
                0.22,
                0.08,
                0.05,
                -0.12,
                1.45,
            ),
            AircraftFamily::Turboprop => (
                vec![
                    station("flight_deck", "Flight Deck Crew", 0.75, 0.0, 160.0, 210.0),
                    station("mid_cabin", "Utility Cabin Zone", -0.55, 0.0, (payload - 160.0).max(0.0), 750.0),
                    station("cargo_pod", "Belly Cargo Pod", -0.80, 0.0, 0.0, 495.0),
                ],
                -0.65,
                0.45,
                0.12,
                -0.02,
                -0.15,
                2.30,
            ),
            AircraftFamily::Glider => (
                vec![
                    station("pilot", "Cockpit Seat", 0.65, 0.0, payload, 110.0),
                    station("water_ballast", "Wing Water Ballast", -0.05, 0.0, 0.0, 160.0),
                ],
                -0.18,
                0.34,
                0.04,
                -0.14,
                0.0,
                0.0,
            ),
            AircraftFamily::RegionalJet => (
                vec![
                    station("crew", "Flight Crew", 5.8, 0.0, 175.0, 240.0),
                    station(
                        "fwd_cabin",
                        "Forward Cabin Rows 1-5",
                        1.8,
                        0.0,
                        (payload - 175.0).max(0.0) * 0.45,
                        ((payload - 175.0).max(0.0) * 0.58).max(2500.0),
                    ),
                    station(
                        "aft_cabin",
                        "Aft Cabin Rows 6-11",
                        -2.2,
                        0.0,
                        (payload - 175.0).max(0.0) * 0.55,
                        ((payload - 175.0).max(0.0) * 0.68).max(3000.0),
                    ),
                    station("aft_bag", "Aft Hold", -4.6, 0.0, 0.0, 1200.0),
                ],
                -1.35,
                0.85,
                0.18,
                -0.45,
                0.05,
                3.60,
            ),
            AircraftFamily::LightRotorcraft => (
                vec![
                    station("pilot", "Right Seat Pilot", 0.88, 0.31, (payload * 0.55).min(95.0), 115.0),
                    station("student", "Left Seat Dual/Pax", 0.88, -0.31, (payload * 0.45).min(85.0), 115.0),
                ],
                -0.14,
                0.22,
                0.11,
                -0.15,
                -0.18,
                0.42,
            ),
            AircraftFamily::UtilityRotorcraft => (
                vec![
                    station("pilots", "Flight Deck Two-Crew", 1.65, 0.0, 170.0, 220.0),
                    station("cabin_pax", "Main Utility Cabin", -0.15, 0.0, (payload - 170.0).max(0.0), 1200.0),
                    station("hoist_gear", "Rescue Hoist & Gear", -0.35, 0.82, 0.0, 220.0),
                ],
                -0.28,
                0.32,
                0.14,
                -0.12,
                -0.25,
                0.65,
            ),
        };

        Self {
            aircraft_id: spec.id.clone(),
            empty_arm_m: empty_arm,
            fuel_arm_long_m: fuel_long,
            fuel_arm_lat_left_m: -lat_tank,
            fuel_arm_lat_right_m: lat_tank,
            aux_fuel_arm_long_m: fuel_long - 0.12,
            stations,
            limits: CgLimits {
                max_ramp_mass_kg: mtow * 1.008,
                max_takeoff_mass_kg: mtow,
                max_landing_mass_kg: mtow * 0.96,
                max_zero_fuel_mass_kg: zfw_max,
                fwd_cg_limit_m: fwd_lim,
                aft_cg_limit_m: aft_lim,
                max_lateral_cg_offset_m: lat_lim,
            },
        }
    }

    pub fn set_station_mass(&mut self, station_id: &str, mass_kg: f64) -> bool {
        if let Some(st) = self.stations.iter_mut().find(|s| s.id == station_id) {
            st.default_mass_kg = mass_kg.clamp(0.0, st.max_mass_kg);
            true
        } else {
            false
        }
    }

    pub fn evaluate(
        &self,
        spec: &AircraftSpec,
        fuel_left_kg: f64,
        fuel_right_kg: f64,
        fuel_aux_kg: f64,
    ) -> WeightBalanceEvaluation {
        let mut mass = spec.mass.empty_mass_kg;
        let mut long_moment = spec.mass.empty_mass_kg * self.empty_arm_m;
        let mut lat_moment = spec.mass.empty_mass_kg * spec.mass.cg_offset_m.y;

        let mut alerts = Vec::new();
        for st in &self.stations {
            if st.default_mass_kg > st.max_mass_kg + 1e-6 {
                alerts.push(format!(
                    "Station '{}' ({:.1} kg) exceeds limit ({:.1} kg).",
                    st.label, st.default_mass_kg, st.max_mass_kg
                ));
            }
            let m = st.default_mass_kg.max(0.0);
            mass += m;
            long_moment += m * st.arm_longitudinal_m;
            lat_moment += m * st.arm_lateral_m;
        }
        let zfw = mass;

        let fuel_mass = (fuel_left_kg + fuel_right_kg + fuel_aux_kg).max(0.0);
        mass += fuel_mass;
        long_moment += (fuel_left_kg + fuel_right_kg) * self.fuel_arm_long_m
            + fuel_aux_kg * self.aux_fuel_arm_long_m;
        lat_moment += fuel_left_kg * self.fuel_arm_lat_left_m
            + fuel_right_kg * self.fuel_arm_lat_right_m;

        let cg_long = long_moment / mass.max(1.0);
        let cg_lat = lat_moment / mass.max(1.0);
        let mac = spec.aero.mean_chord_m.max(0.5);
        let le_mac = self.limits.fwd_cg_limit_m - 0.14 * mac;
        let cg_pct_mac = ((cg_long - le_mac) / mac) * 100.0;

        let mut within_mass = true;
        if mass > self.limits.max_takeoff_mass_kg {
            within_mass = false;
            alerts.push(format!(
                "Gross mass {:.1} kg exceeds MTOW {:.1} kg.",
                mass, self.limits.max_takeoff_mass_kg
            ));
        }
        if zfw > self.limits.max_zero_fuel_mass_kg {
            within_mass = false;
            alerts.push(format!(
                "Zero-fuel mass {:.1} kg exceeds MZFW {:.1} kg.",
                zfw, self.limits.max_zero_fuel_mass_kg
            ));
        }

        let mut within_cg = true;
        if cg_long < self.limits.fwd_cg_limit_m {
            within_cg = false;
            alerts.push(format!(
                "CG ({:.3} m) forward of limit ({:.3} m).",
                cg_long, self.limits.fwd_cg_limit_m
            ));
        }
        if cg_long > self.limits.aft_cg_limit_m {
            within_cg = false;
            alerts.push(format!(
                "CG ({:.3} m) aft of limit ({:.3} m).",
                cg_long, self.limits.aft_cg_limit_m
            ));
        }
        if cg_lat.abs() > self.limits.max_lateral_cg_offset_m {
            within_cg = false;
            alerts.push(format!(
                "Lateral CG offset ({:.3} m) exceeds {:.3} m limit.",
                cg_lat, self.limits.max_lateral_cg_offset_m
            ));
        }

        WeightBalanceEvaluation {
            total_mass_kg: mass,
            zero_fuel_mass_kg: zfw,
            fuel_mass_kg: fuel_mass,
            cg_longitudinal_m: cg_long,
            cg_lateral_m: cg_lat,
            cg_percent_mac: cg_pct_mac,
            within_mass_limits: within_mass,
            within_cg_envelope: within_cg,
            flight_legal: within_mass && within_cg && alerts.is_empty(),
            alerts,
        }
    }
}

/// Computes density-altitude corrected takeoff/landing/climb performance for POH briefing.
pub fn compute_performance_card(
    spec: &AircraftSpec,
    actual_mass_kg: f64,
    atm: &AtmosphereSample,
    headwind_kt: f64,
    runway_slope_pct: f64,
) -> PerformanceCard {
    let mass_ratio = (actual_mass_kg / spec.mass.max_takeoff_mass_kg).clamp(0.55, 1.15);
    let mass_speed_scale = mass_ratio.sqrt();
    let vr_corr = spec.limits.vr_kt * mass_speed_scale;
    let vx_corr = spec.limits.vx_kt * mass_speed_scale;
    let vy_corr = spec.limits.vy_kt * mass_speed_scale;
    let vref = (spec.limits.vs0_kt * 1.3 * mass_speed_scale).max(40.0);

    let sigma = atm.sigma.clamp(0.45, 1.25);
    let tas_vr_mps = (vr_corr * 0.514444) / sigma.sqrt();
    let headwind_mps = (headwind_kt * 0.514444).clamp(-15.0, 25.0);
    let ground_lift_speed = (tas_vr_mps - headwind_mps * 0.85).max(8.0);

    let power_avail = match spec.propulsion.kind {
        EngineKind::PistonProp | EngineKind::PistonRotor => {
            spec.propulsion.max_power_watts * sigma.powf(spec.propulsion.altitude_lapse_exp.max(0.7))
        }
        EngineKind::Turboprop | EngineKind::TurboshaftRotor => {
            spec.propulsion.max_power_watts * sigma.powf(spec.propulsion.altitude_lapse_exp.max(0.55))
        }
        EngineKind::Turbofan => {
            spec.propulsion.max_static_thrust_n * tas_vr_mps * sigma.powf(0.72)
        }
        EngineKind::UnpoweredGlider => 0.0,
    };

    let thrust_mid = if spec.propulsion.kind == EngineKind::Turbofan {
        spec.propulsion.max_static_thrust_n * sigma.powf(0.75) * 0.88
    } else if spec.propulsion.kind == EngineKind::UnpoweredGlider {
        actual_mass_kg * 3.8 // aerotow pull
    } else {
        (power_avail * spec.propulsion.prop_efficiency_nominal) / (ground_lift_speed * 0.65).max(12.0)
    };
    let rolling_res = actual_mass_kg * 9.80665 * (0.025 + runway_slope_pct * 0.01);
    let net_accel = ((thrust_mid - rolling_res) / actual_mass_kg).max(0.75);

    let base_roll_m = (ground_lift_speed * ground_lift_speed) / (2.0 * net_accel);
    let takeoff_roll = if spec.family.is_rotorcraft() {
        18.0 * mass_ratio
    } else {
        base_roll_m.clamp(80.0, 2900.0)
    };
    let takeoff_50ft = takeoff_roll * 1.58;

    let landing_speed_mps = ((vref * 0.514444) / sigma.sqrt() - headwind_mps * 0.8).max(9.0);
    let landing_decel = if spec.propulsion.has_reverse_thrust { 4.4 } else { 3.3 };
    let landing_roll = if spec.family.is_rotorcraft() {
        22.0 * mass_ratio
    } else {
        (landing_speed_mps * landing_speed_mps / (2.0 * landing_decel)).clamp(70.0, 1800.0)
    };

    let vy_mps = vy_corr * 0.514444 / sigma.sqrt();
    let drag_est = 0.5 * atm.density_kgm3 * vy_mps * vy_mps * spec.aero.wing_area_m2 * 0.045
        + (actual_mass_kg * 9.80665).powi(2) / (0.5 * atm.density_kgm3 * vy_mps * vy_mps * spec.aero.wing_area_m2 * 16.0);
    let power_req = drag_est * vy_mps;
    let roc_mps = if spec.propulsion.kind == EngineKind::UnpoweredGlider {
        -0.65
    } else {
        ((power_avail * 0.78 - power_req) / (actual_mass_kg * 9.80665)).clamp(-1.0, 24.0)
    };

    let (hover_ige, hover_oge) = if let Some(rotor) = &spec.rotor {
        let disk_area = std::f64::consts::PI * rotor.main_rotor_radius_m.powi(2);
        let weight_n = actual_mass_kg * 9.80665;
        let p_ideal = weight_n.powf(1.5) / (2.0 * atm.density_kgm3 * disk_area).sqrt();
        let p_oge_req = p_ideal * 1.18;
        let p_ige_req = p_ideal * 0.96;
        let margin_ige = ((power_avail - p_ige_req) / p_ige_req) * 100.0;
        let margin_oge = ((power_avail - p_oge_req) / p_oge_req) * 100.0;
        (Some(margin_ige), Some(margin_oge))
    } else {
        (None, None)
    };

    PerformanceCard {
        density_altitude_ft: atm.density_alt_ft,
        aircraft_mass_kg: actual_mass_kg,
        vr_corrected_kt: vr_corr,
        vx_corrected_kt: vx_corr,
        vy_corrected_kt: vy_corr,
        approach_vref_kt: vref,
        takeoff_ground_roll_m: takeoff_roll,
        takeoff_50ft_distance_m: takeoff_50ft,
        landing_ground_roll_m: landing_roll,
        estimated_roc_fpm: roc_mps * 196.8504,
        hover_ige_margin_pct: hover_ige,
        hover_oge_margin_pct: hover_oge,
    }
}

fn station(
    id: &str,
    label: &str,
    arm_long: f64,
    arm_lat: f64,
    default_mass: f64,
    max_mass: f64,
) -> LoadingStation {
    LoadingStation {
        id: id.into(),
        label: label.into(),
        arm_longitudinal_m: arm_long,
        arm_lateral_m: arm_lat,
        default_mass_kg: default_mass,
        max_mass_kg: max_mass,
    }
}
