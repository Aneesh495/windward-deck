//! Six distinct civilian aircraft families shipped with Windward Deck.

use crate::schema::*;
use serde::{Deserialize, Serialize};
use wd_math::{DVec3, ExtrapolationMode, Table1D, Table2D, HP_TO_WATTS, LBS_TO_KG, SLUG_FT2_TO_KG_M2};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ShippedAircraftId {
    Wd172Skycrest,
    Wd208Caravaner,
    Wd24Albatross,
    Wd750Meridian,
    Wd22Sparrowhawk,
    Wd412Alpine,
}

impl ShippedAircraftId {
    pub const ALL: [Self; 6] = [
        Self::Wd172Skycrest,
        Self::Wd208Caravaner,
        Self::Wd24Albatross,
        Self::Wd750Meridian,
        Self::Wd22Sparrowhawk,
        Self::Wd412Alpine,
    ];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Wd172Skycrest => "wd172_skycrest",
            Self::Wd208Caravaner => "wd208_caravaner",
            Self::Wd24Albatross => "wd24_albatross",
            Self::Wd750Meridian => "wd750_meridian",
            Self::Wd22Sparrowhawk => "wd22_sparrowhawk",
            Self::Wd412Alpine => "wd412_alpine",
        }
    }

    pub fn build(self) -> AircraftSpec {
        let mut spec = match self {
            Self::Wd172Skycrest => build_wd172_skycrest(),
            Self::Wd208Caravaner => build_wd208_caravaner(),
            Self::Wd24Albatross => build_wd24_albatross(),
            Self::Wd750Meridian => build_wd750_meridian(),
            Self::Wd22Sparrowhawk => build_wd22_sparrowhawk(),
            Self::Wd412Alpine => build_wd412_alpine(),
        };
        spec.provenance.spec_sha256 = spec.compute_canonical_sha256();
        spec
    }
}

pub fn all_aircraft() -> Vec<AircraftSpec> {
    ShippedAircraftId::ALL.iter().map(|id| id.build()).collect()
}

pub fn get_aircraft_by_id(id: &str) -> Result<AircraftSpec, AircraftError> {
    let normalized = id.trim().to_ascii_lowercase();
    for item in ShippedAircraftId::ALL {
        if item.as_str() == normalized {
            let spec = item.build();
            spec.validate()?;
            return Ok(spec);
        }
    }
    Err(AircraftError::UnknownAircraft { id: id.to_string() })
}

fn fixed_wing_tricycle_gear(
    nose_x: f64,
    main_x: f64,
    main_y: f64,
    wheel_z: f64,
    mass_kg: f64,
) -> LandingGearSpec {
    let k_main = mass_kg * 28.0;
    let c_main = mass_kg * 4.6;
    let k_nose = mass_kg * 19.0;
    let c_nose = mass_kg * 3.8;
    LandingGearSpec {
        points: vec![
            GearPointSpec {
                name: "nose".into(),
                pos_body_m: DVec3::new(nose_x, 0.0, wheel_z),
                strut_travel_m: 0.28,
                spring_n_per_m: k_nose,
                damper_ns_per_m: c_nose,
                rolling_mu: 0.022,
                braking_mu: 0.022,
                lateral_mu: 0.85,
                steerable: true,
                max_steering_deg: 28.0,
                is_skid: false,
            },
            GearPointSpec {
                name: "left_main".into(),
                pos_body_m: DVec3::new(main_x, -main_y, wheel_z),
                strut_travel_m: 0.30,
                spring_n_per_m: k_main,
                damper_ns_per_m: c_main,
                rolling_mu: 0.022,
                braking_mu: 0.68,
                lateral_mu: 0.92,
                steerable: false,
                max_steering_deg: 0.0,
                is_skid: false,
            },
            GearPointSpec {
                name: "right_main".into(),
                pos_body_m: DVec3::new(main_x, main_y, wheel_z),
                strut_travel_m: 0.30,
                spring_n_per_m: k_main,
                damper_ns_per_m: c_main,
                rolling_mu: 0.022,
                braking_mu: 0.68,
                lateral_mu: 0.92,
                steerable: false,
                max_steering_deg: 0.0,
                is_skid: false,
            },
        ],
        max_touchdown_sink_mps: 3.8,
    }
}

fn helicopter_skid_gear(fwd_x: f64, aft_x: f64, half_track_y: f64, skid_z: f64, mass_kg: f64) -> LandingGearSpec {
    let k = mass_kg * 24.0;
    let c = mass_kg * 5.2;
    let mut points = Vec::with_capacity(4);
    for (name, x, y) in [
        ("skid_fl", fwd_x, -half_track_y),
        ("skid_fr", fwd_x, half_track_y),
        ("skid_al", aft_x, -half_track_y),
        ("skid_ar", aft_x, half_track_y),
    ] {
        points.push(GearPointSpec {
            name: name.into(),
            pos_body_m: DVec3::new(x, y, skid_z),
            strut_travel_m: 0.22,
            spring_n_per_m: k,
            damper_ns_per_m: c,
            rolling_mu: 0.42,
            braking_mu: 0.52,
            lateral_mu: 0.78,
            steerable: false,
            max_steering_deg: 0.0,
            is_skid: true,
        });
    }
    LandingGearSpec {
        points,
        max_touchdown_sink_mps: 3.2,
    }
}

fn build_wd172_skycrest() -> AircraftSpec {
    // Geometry & mass calibrated against public JSBSim C172P-class reference parameters
    let alphas = vec![-12.0, -6.0, 0.0, 4.0, 8.0, 12.0, 15.0, 17.5, 22.0, 30.0];
    let flaps = vec![0.0, 0.5, 1.0];
    let cl_vals = vec![
        -0.68, -0.45, -0.25, // -12
        -0.25, -0.02, 0.16,  // -6
         0.26,  0.52, 0.76,  //  0
         0.68,  0.94, 1.16,  //  4
         1.06,  1.30, 1.50,  //  8
         1.36,  1.56, 1.72,  // 12
         1.50,  1.64, 1.78,  // 15
         1.32,  1.42, 1.52,  // 17.5 post-stall drop
         0.98,  1.06, 1.14,  // 22
         0.78,  0.84, 0.90,  // 30
    ];
    let cd_vals = vec![
        0.078, 0.095, 0.122, // -12
        0.038, 0.052, 0.076, // -6
        0.027, 0.042, 0.068, //  0
        0.034, 0.052, 0.080, //  4
        0.054, 0.076, 0.106, //  8
        0.084, 0.112, 0.145, // 12
        0.118, 0.148, 0.184, // 15
        0.195, 0.228, 0.262, // 17.5
        0.310, 0.340, 0.375, // 22
        0.480, 0.510, 0.545, // 30
    ];
    let cm = vec![0.11, 0.06, 0.015, -0.028, -0.072, -0.115, -0.155, -0.22, -0.29, -0.36];

    AircraftSpec {
        schema_version: ConfigVersion::default(),
        id: "wd172_skycrest".into(),
        display_name: "WD-172 Skycrest".into(),
        icao_type_designator: "C172".into(),
        family: AircraftFamily::Trainer,
        description: "Four-seat high-wing single-engine piston trainer with fixed tricycle gear and forgiving stall behavior.".into(),
        mass: MassInertiaSpec {
            empty_mass_kg: 1640.0 * LBS_TO_KG,
            default_payload_kg: 340.0 * LBS_TO_KG,
            max_takeoff_mass_kg: 2550.0 * LBS_TO_KG,
            ixx_kgm2: 948.0 * SLUG_FT2_TO_KG_M2,
            iyy_kgm2: 1346.0 * SLUG_FT2_TO_KG_M2,
            izz_kgm2: 1967.0 * SLUG_FT2_TO_KG_M2,
            ixz_kgm2: 0.0,
            cg_offset_m: DVec3::new(0.0, 0.0, 0.0),
        },
        propulsion: PropulsionSpec {
            kind: EngineKind::PistonProp,
            engine_count: 1,
            max_power_watts: 180.0 * HP_TO_WATTS,
            max_static_thrust_n: 2650.0,
            prop_diameter_m: 1.93,
            prop_efficiency_nominal: 0.81,
            max_fuel_flow_kgps: 0.0125,
            spool_tau_s: 0.35,
            has_reverse_thrust: false,
            altitude_lapse_exp: 1.15,
            torque_reaction_factor: 0.22,
        },
        rotor: None,
        aero: AeroTables {
            wing_area_m2: 16.17,
            wing_span_m: 11.00,
            mean_chord_m: 1.49,
            cl_alpha_flap: Table2D::new("wd172_cl", alphas.clone(), flaps.clone(), cl_vals, ExtrapolationMode::Clamp).unwrap(),
            cd_alpha_flap: Table2D::new("wd172_cd", alphas.clone(), flaps, cd_vals, ExtrapolationMode::Clamp).unwrap(),
            cm_alpha: Table1D::new("wd172_cm", alphas, cm, ExtrapolationMode::Clamp).unwrap(),
            induced_drag_k: 0.054,
            mach_crit: 0.72,
            cl_da: 0.175,
            cm_de: -0.95,
            cn_dr: -0.105,
            cy_beta: -0.31,
            cl_beta: -0.089,
            cn_beta: 0.065,
            cl_p: -0.47,
            cm_q: -12.4,
            cn_r: -0.099,
            ground_effect_lift_boost: 0.14,
            gear_drag_delta_cd: 0.0,
            spoiler_drag_delta_cd: 0.0,
            spoiler_lift_delta_cl: 0.0,
            stall_alpha_deg: 15.8,
            flap_detents_deg: vec![0.0, 10.0, 20.0, 30.0],
            has_retractable_gear: false,
        },
        gear: fixed_wing_tricycle_gear(1.65, -0.42, 1.24, 1.18, 1040.0),
        fuel: FuelSpec {
            left_capacity_kg: 76.0,
            right_capacity_kg: 76.0,
            aux_capacity_kg: 0.0,
            default_fraction: 0.72,
        },
        electrical: ElectricalSpec {
            bus_nominal_volts: 28.0,
            battery_capacity_ah: 24.0,
            alternator_max_amps: 60.0,
            avionics_load_amps: 11.5,
            lights_load_amps: 8.5,
        },
        limits: CockpitLimits {
            vs0_kt: 40.0,
            vs1_kt: 48.0,
            vr_kt: 55.0,
            vx_kt: 62.0,
            vy_kt: 74.0,
            vfe_kt: 85.0,
            vno_kt: 129.0,
            vne_kt: 163.0,
            max_g_pos: 3.8,
            max_g_neg: -1.52,
            cockpit_eye_body_m: DVec3::new(0.22, -0.26, -0.58),
            chase_distance_m: 14.5,
        },
        provenance: ProvenanceRecord {
            asset_id: "aircraft/wd172_skycrest".into(),
            author: "Windward Deck Originals".into(),
            license: "MIT".into(),
            source_note: "Original parametric trainer model calibrated against documented public C172-class stability derivatives and POH V-speeds.".into(),
            reference_url: "https://github.com/JSBSim-Team/jsbsim".into(),
            spec_sha256: String::new(),
        },
    }
}

fn build_wd208_caravaner() -> AircraftSpec {
    let alphas = vec![-12.0, -6.0, 0.0, 4.0, 8.0, 12.0, 15.5, 18.0, 24.0, 32.0];
    let flaps = vec![0.0, 0.5, 1.0];
    let cl_vals = vec![
        -0.72, -0.46, -0.22,
        -0.22,  0.04,  0.26,
         0.31,  0.64,  0.94,
         0.74,  1.06,  1.34,
         1.14,  1.46,  1.72,
         1.44,  1.72,  1.94,
         1.62,  1.84,  2.02,
         1.38,  1.54,  1.66,
         1.02,  1.12,  1.20,
         0.80,  0.86,  0.94,
    ];
    let cd_vals = vec![
        0.088, 0.110, 0.145,
        0.044, 0.062, 0.094,
        0.032, 0.052, 0.084,
        0.042, 0.065, 0.098,
        0.066, 0.092, 0.128,
        0.102, 0.132, 0.170,
        0.142, 0.176, 0.215,
        0.220, 0.256, 0.295,
        0.340, 0.375, 0.415,
        0.520, 0.555, 0.590,
    ];
    let cm = vec![0.13, 0.07, 0.012, -0.035, -0.086, -0.135, -0.18, -0.25, -0.32, -0.39];

    AircraftSpec {
        schema_version: ConfigVersion::default(),
        id: "wd208_caravaner".into(),
        display_name: "WD-208 Caravaner".into(),
        icao_type_designator: "C208".into(),
        family: AircraftFamily::Turboprop,
        description: "Rugged single-engine utility turboprop built for short bush strips, cargo runs, and mountain valleys with beta/reverse prop.".into(),
        mass: MassInertiaSpec {
            empty_mass_kg: 2145.0,
            default_payload_kg: 820.0,
            max_takeoff_mass_kg: 3970.0,
            ixx_kgm2: 6400.0,
            iyy_kgm2: 9800.0,
            izz_kgm2: 14200.0,
            ixz_kgm2: 240.0,
            cg_offset_m: DVec3::new(0.0, 0.0, 0.0),
        },
        propulsion: PropulsionSpec {
            kind: EngineKind::Turboprop,
            engine_count: 1,
            max_power_watts: 867.0 * HP_TO_WATTS,
            max_static_thrust_n: 11_400.0,
            prop_diameter_m: 2.69,
            prop_efficiency_nominal: 0.85,
            max_fuel_flow_kgps: 0.056,
            spool_tau_s: 1.15,
            has_reverse_thrust: true,
            altitude_lapse_exp: 0.82,
            torque_reaction_factor: 0.34,
        },
        rotor: None,
        aero: AeroTables {
            wing_area_m2: 25.96,
            wing_span_m: 15.88,
            mean_chord_m: 1.66,
            cl_alpha_flap: Table2D::new("wd208_cl", alphas.clone(), flaps.clone(), cl_vals, ExtrapolationMode::Clamp).unwrap(),
            cd_alpha_flap: Table2D::new("wd208_cd", alphas.clone(), flaps, cd_vals, ExtrapolationMode::Clamp).unwrap(),
            cm_alpha: Table1D::new("wd208_cm", alphas, cm, ExtrapolationMode::Clamp).unwrap(),
            induced_drag_k: 0.044,
            mach_crit: 0.68,
            cl_da: 0.165,
            cm_de: -1.05,
            cn_dr: -0.125,
            cy_beta: -0.38,
            cl_beta: -0.095,
            cn_beta: 0.082,
            cl_p: -0.51,
            cm_q: -14.2,
            cn_r: -0.13,
            ground_effect_lift_boost: 0.16,
            gear_drag_delta_cd: 0.0,
            spoiler_drag_delta_cd: 0.0,
            spoiler_lift_delta_cl: 0.0,
            stall_alpha_deg: 16.0,
            flap_detents_deg: vec![0.0, 10.0, 20.0, 30.0],
            has_retractable_gear: false,
        },
        gear: fixed_wing_tricycle_gear(2.55, -0.55, 1.78, 1.56, 3600.0),
        fuel: FuelSpec {
            left_capacity_kg: 505.0,
            right_capacity_kg: 505.0,
            aux_capacity_kg: 0.0,
            default_fraction: 0.65,
        },
        electrical: ElectricalSpec {
            bus_nominal_volts: 28.0,
            battery_capacity_ah: 42.0,
            alternator_max_amps: 200.0,
            avionics_load_amps: 22.0,
            lights_load_amps: 14.0,
        },
        limits: CockpitLimits {
            vs0_kt: 61.0,
            vs1_kt: 73.0,
            vr_kt: 76.0,
            vx_kt: 85.0,
            vy_kt: 104.0,
            vfe_kt: 125.0,
            vno_kt: 175.0,
            vne_kt: 205.0,
            max_g_pos: 3.4,
            max_g_neg: -1.4,
            cockpit_eye_body_m: DVec3::new(0.68, -0.34, -0.78),
            chase_distance_m: 19.5,
        },
        provenance: ProvenanceRecord {
            asset_id: "aircraft/wd208_caravaner".into(),
            author: "Windward Deck Originals".into(),
            license: "MIT".into(),
            source_note: "Original utility turboprop flight model calibrated to single-engine bush turboprop geometry and spool dynamics.".into(),
            reference_url: "https://github.com/JSBSim-Team/jsbsim".into(),
            spec_sha256: String::new(),
        },
    }
}

fn build_wd24_albatross() -> AircraftSpec {
    // High aspect ratio ~ 28.5, L/D ~ 44, sensitive rudder & airbrakes
    let alphas = vec![-10.0, -4.0, 0.0, 3.0, 6.0, 9.5, 13.0, 16.0, 22.0];
    let flaps = vec![0.0, 0.5, 1.0];
    let cl_vals = vec![
        -0.55, -0.45, -0.35,
        -0.12,  0.02,  0.14,
         0.32,  0.48,  0.62,
         0.68,  0.84,  0.98,
         1.02,  1.16,  1.28,
         1.34,  1.44,  1.54,
         1.44,  1.50,  1.56,
         1.10,  1.15,  1.20,
         0.82,  0.86,  0.90,
    ];
    let cd_vals = vec![
        0.042, 0.048, 0.056,
        0.013, 0.015, 0.018,
        0.0085, 0.010, 0.013,
        0.0095, 0.012, 0.016,
        0.014, 0.018, 0.023,
        0.024, 0.029, 0.036,
        0.045, 0.052, 0.062,
        0.135, 0.145, 0.158,
        0.260, 0.275, 0.295,
    ];
    let cm = vec![0.09, 0.045, 0.01, -0.02, -0.055, -0.092, -0.14, -0.21, -0.29];

    AircraftSpec {
        schema_version: ConfigVersion::default(),
        id: "wd24_albatross".into(),
        display_name: "WD-24 Albatross".into(),
        icao_type_designator: "GLID".into(),
        family: AircraftFamily::Glider,
        description: "18-meter composite competition sailplane with high lift-to-drag ratio, airbrakes, and thermal/ridge soaring capability.".into(),
        mass: MassInertiaSpec {
            empty_mass_kg: 345.0,
            default_payload_kg: 95.0,
            max_takeoff_mass_kg: 525.0,
            ixx_kgm2: 1850.0,
            iyy_kgm2: 640.0,
            izz_kgm2: 2410.0,
            ixz_kgm2: 18.0,
            cg_offset_m: DVec3::new(0.0, 0.0, 0.0),
        },
        propulsion: PropulsionSpec {
            kind: EngineKind::UnpoweredGlider,
            engine_count: 0,
            max_power_watts: 0.0,
            max_static_thrust_n: 0.0,
            prop_diameter_m: 0.0,
            prop_efficiency_nominal: 0.0,
            max_fuel_flow_kgps: 0.0,
            spool_tau_s: 0.1,
            has_reverse_thrust: false,
            altitude_lapse_exp: 0.0,
            torque_reaction_factor: 0.0,
        },
        rotor: None,
        aero: AeroTables {
            wing_area_m2: 11.4,
            wing_span_m: 18.0,
            mean_chord_m: 0.65,
            cl_alpha_flap: Table2D::new("wd24_cl", alphas.clone(), flaps.clone(), cl_vals, ExtrapolationMode::Clamp).unwrap(),
            cd_alpha_flap: Table2D::new("wd24_cd", alphas.clone(), flaps, cd_vals, ExtrapolationMode::Clamp).unwrap(),
            cm_alpha: Table1D::new("wd24_cm", alphas, cm, ExtrapolationMode::Clamp).unwrap(),
            induced_drag_k: 0.0128,
            mach_crit: 0.65,
            cl_da: 0.145,
            cm_de: -1.15,
            cn_dr: -0.092,
            cy_beta: -0.24,
            cl_beta: -0.068,
            cn_beta: 0.048,
            cl_p: -0.62,
            cm_q: -16.5,
            cn_r: -0.075,
            ground_effect_lift_boost: 0.20,
            gear_drag_delta_cd: 0.008,
            spoiler_drag_delta_cd: 0.095,
            spoiler_lift_delta_cl: -0.24,
            stall_alpha_deg: 13.4,
            flap_detents_deg: vec![0.0, 8.0, 16.0],
            has_retractable_gear: true,
        },
        gear: LandingGearSpec {
            points: vec![
                GearPointSpec {
                    name: "main_monowheel".into(),
                    pos_body_m: DVec3::new(0.15, 0.0, 0.54),
                    strut_travel_m: 0.18,
                    spring_n_per_m: 16_000.0,
                    damper_ns_per_m: 2_600.0,
                    rolling_mu: 0.018,
                    braking_mu: 0.65,
                    lateral_mu: 0.88,
                    steerable: false,
                    max_steering_deg: 0.0,
                    is_skid: false,
                },
                GearPointSpec {
                    name: "tail_wheel".into(),
                    pos_body_m: DVec3::new(-3.8, 0.0, 0.42),
                    strut_travel_m: 0.12,
                    spring_n_per_m: 9_000.0,
                    damper_ns_per_m: 1_400.0,
                    rolling_mu: 0.025,
                    braking_mu: 0.025,
                    lateral_mu: 0.72,
                    steerable: true,
                    max_steering_deg: 15.0,
                    is_skid: false,
                },
                GearPointSpec {
                    name: "left_wing_skid".into(),
                    pos_body_m: DVec3::new(0.0, -8.8, 0.18),
                    strut_travel_m: 0.12,
                    spring_n_per_m: 7_500.0,
                    damper_ns_per_m: 1_200.0,
                    rolling_mu: 0.28,
                    braking_mu: 0.28,
                    lateral_mu: 0.45,
                    steerable: false,
                    max_steering_deg: 0.0,
                    is_skid: true,
                },
                GearPointSpec {
                    name: "right_wing_skid".into(),
                    pos_body_m: DVec3::new(0.0, 8.8, 0.18),
                    strut_travel_m: 0.12,
                    spring_n_per_m: 7_500.0,
                    damper_ns_per_m: 1_200.0,
                    rolling_mu: 0.28,
                    braking_mu: 0.28,
                    lateral_mu: 0.45,
                    steerable: false,
                    max_steering_deg: 0.0,
                    is_skid: true,
                },
            ],
            max_touchdown_sink_mps: 3.0,
        },
        fuel: FuelSpec {
            left_capacity_kg: 0.0,
            right_capacity_kg: 0.0,
            aux_capacity_kg: 0.0,
            default_fraction: 0.0,
        },
        electrical: ElectricalSpec {
            bus_nominal_volts: 12.0,
            battery_capacity_ah: 14.0,
            alternator_max_amps: 0.0,
            avionics_load_amps: 2.2,
            lights_load_amps: 0.8,
        },
        limits: CockpitLimits {
            vs0_kt: 38.0,
            vs1_kt: 42.0,
            vr_kt: 46.0,
            vx_kt: 52.0,
            vy_kt: 58.0,
            vfe_kt: 95.0,
            vno_kt: 118.0,
            vne_kt: 152.0,
            max_g_pos: 5.3,
            max_g_neg: -2.65,
            cockpit_eye_body_m: DVec3::new(0.55, 0.0, -0.32),
            chase_distance_m: 17.5,
        },
        provenance: ProvenanceRecord {
            asset_id: "aircraft/wd24_albatross".into(),
            author: "Windward Deck Originals".into(),
            license: "MIT".into(),
            source_note: "Original 18m sailplane aerodynamic polar with airbrake increment and monowheel ground contact.".into(),
            reference_url: "https://github.com/JSBSim-Team/jsbsim".into(),
            spec_sha256: String::new(),
        },
    }
}

fn build_wd750_meridian() -> AircraftSpec {
    let alphas = vec![-10.0, -4.0, 0.0, 4.0, 8.0, 12.0, 15.0, 18.0, 24.0];
    let flaps = vec![0.0, 0.5, 1.0];
    let cl_vals = vec![
        -0.62, -0.34, -0.08,
        -0.18,  0.14,  0.42,
         0.22,  0.62,  0.98,
         0.64,  1.06,  1.42,
         1.02,  1.44,  1.80,
         1.34,  1.72,  2.06,
         1.44,  1.78,  2.10,
         1.16,  1.42,  1.66,
         0.85,  1.02,  1.18,
    ];
    let cd_vals = vec![
        0.072, 0.100, 0.138,
        0.032, 0.056, 0.088,
        0.022, 0.044, 0.078,
        0.030, 0.056, 0.092,
        0.052, 0.084, 0.124,
        0.090, 0.126, 0.168,
        0.136, 0.175, 0.222,
        0.225, 0.268, 0.315,
        0.370, 0.410, 0.455,
    ];
    let cm = vec![0.14, 0.07, 0.015, -0.04, -0.095, -0.15, -0.21, -0.29, -0.38];

    AircraftSpec {
        schema_version: ConfigVersion::default(),
        id: "wd750_meridian".into(),
        display_name: "WD-750 Meridian".into(),
        icao_type_designator: "E175".into(),
        family: AircraftFamily::RegionalJet,
        description: "Twin-turbofan regional jetliner with swept wings, retractable gear, flight spoilers, and high-altitude Mach cruise capability.".into(),
        mass: MassInertiaSpec {
            empty_mass_kg: 21_500.0,
            default_payload_kg: 5_200.0,
            max_takeoff_mass_kg: 37_500.0,
            ixx_kgm2: 185_000.0,
            iyy_kgm2: 420_000.0,
            izz_kgm2: 560_000.0,
            ixz_kgm2: 9_500.0,
            cg_offset_m: DVec3::new(0.0, 0.0, 0.0),
        },
        propulsion: PropulsionSpec {
            kind: EngineKind::Turbofan,
            engine_count: 2,
            max_power_watts: 0.0,
            max_static_thrust_n: 124_000.0,
            prop_diameter_m: 0.0,
            prop_efficiency_nominal: 0.0,
            max_fuel_flow_kgps: 0.92,
            spool_tau_s: 2.35,
            has_reverse_thrust: true,
            altitude_lapse_exp: 0.72,
            torque_reaction_factor: 0.0,
        },
        rotor: None,
        aero: AeroTables {
            wing_area_m2: 72.7,
            wing_span_m: 26.0,
            mean_chord_m: 3.15,
            cl_alpha_flap: Table2D::new("wd750_cl", alphas.clone(), flaps.clone(), cl_vals, ExtrapolationMode::Clamp).unwrap(),
            cd_alpha_flap: Table2D::new("wd750_cd", alphas.clone(), flaps, cd_vals, ExtrapolationMode::Clamp).unwrap(),
            cm_alpha: Table1D::new("wd750_cm", alphas, cm, ExtrapolationMode::Clamp).unwrap(),
            induced_drag_k: 0.042,
            mach_crit: 0.78,
            cl_da: 0.145,
            cm_de: -1.18,
            cn_dr: -0.145,
            cy_beta: -0.44,
            cl_beta: -0.115,
            cn_beta: 0.105,
            cl_p: -0.46,
            cm_q: -16.8,
            cn_r: -0.18,
            ground_effect_lift_boost: 0.15,
            gear_drag_delta_cd: 0.022,
            spoiler_drag_delta_cd: 0.075,
            spoiler_lift_delta_cl: -0.28,
            stall_alpha_deg: 15.2,
            flap_detents_deg: vec![0.0, 10.0, 22.0, 35.0],
            has_retractable_gear: true,
        },
        gear: fixed_wing_tricycle_gear(8.8, -1.1, 2.45, 2.15, 29_500.0),
        fuel: FuelSpec {
            left_capacity_kg: 3_600.0,
            right_capacity_kg: 3_600.0,
            aux_capacity_kg: 2_200.0,
            default_fraction: 0.58,
        },
        electrical: ElectricalSpec {
            bus_nominal_volts: 28.0,
            battery_capacity_ah: 88.0,
            alternator_max_amps: 500.0,
            avionics_load_amps: 65.0,
            lights_load_amps: 28.0,
        },
        limits: CockpitLimits {
            vs0_kt: 102.0,
            vs1_kt: 118.0,
            vr_kt: 128.0,
            vx_kt: 148.0,
            vy_kt: 210.0,
            vfe_kt: 205.0,
            vno_kt: 295.0,
            vne_kt: 330.0,
            max_g_pos: 2.5,
            max_g_neg: -1.0,
            cockpit_eye_body_m: DVec3::new(9.6, -0.46, -1.12),
            chase_distance_m: 34.0,
        },
        provenance: ProvenanceRecord {
            asset_id: "aircraft/wd750_meridian".into(),
            author: "Windward Deck Originals".into(),
            license: "MIT".into(),
            source_note: "Original twin-jet regional airliner model with Mach wave drag rise, retractable gear, and turbine spool lag.".into(),
            reference_url: "https://github.com/JSBSim-Team/jsbsim".into(),
            spec_sha256: String::new(),
        },
    }
}

fn build_wd22_sparrowhawk() -> AircraftSpec {
    // Light 2-seat piston helicopter: low rotor inertia, crisp cyclic, responsive autorotation flare
    let alphas = vec![-20.0, 0.0, 20.0];
    let flaps = vec![0.0, 1.0];
    let cl_vals = vec![0.0, 0.0, 0.02, 0.02, -0.02, -0.02];
    let cd_vals = vec![0.55, 0.55, 0.42, 0.42, 0.58, 0.58];
    let cm = vec![0.02, 0.0, -0.02];

    AircraftSpec {
        schema_version: ConfigVersion::default(),
        id: "wd22_sparrowhawk".into(),
        display_name: "WD-22 Sparrowhawk".into(),
        icao_type_designator: "R22".into(),
        family: AircraftFamily::LightRotorcraft,
        description: "Nimble two-seat piston light helicopter with low-inertia teetering rotor, dual skids, and crisp autorotation training characteristics.".into(),
        mass: MassInertiaSpec {
            empty_mass_kg: 399.0,
            default_payload_kg: 155.0,
            max_takeoff_mass_kg: 622.0,
            ixx_kgm2: 310.0,
            iyy_kgm2: 740.0,
            izz_kgm2: 580.0,
            ixz_kgm2: 20.0,
            cg_offset_m: DVec3::new(0.0, 0.0, 0.0),
        },
        propulsion: PropulsionSpec {
            kind: EngineKind::PistonRotor,
            engine_count: 1,
            max_power_watts: 145.0 * HP_TO_WATTS,
            max_static_thrust_n: 0.0,
            prop_diameter_m: 0.0,
            prop_efficiency_nominal: 0.0,
            max_fuel_flow_kgps: 0.011,
            spool_tau_s: 0.25,
            has_reverse_thrust: false,
            altitude_lapse_exp: 1.08,
            torque_reaction_factor: 1.0,
        },
        rotor: Some(RotorSpec {
            main_rotor_radius_m: 3.84,
            blade_count: 2,
            blade_chord_m: 0.18,
            nominal_rpm: 510.0,
            min_autorot_rpm: 410.0,
            max_overspeed_rpm: 560.0,
            rotor_inertia_kgm2: 185.0,
            blade_cd0: 0.0082,
            blade_lift_slope: 5.73,
            collective_min_deg: 0.5,
            collective_max_deg: 14.5,
            max_cyclic_tilt_deg: 9.5,
            tail_rotor_arm_m: 4.55,
            tail_rotor_max_thrust_n: 1_280.0,
            mast_offset_m: DVec3::new(0.0, 0.0, -1.25),
            flapping_stiffness_nm_rad: 2_600.0,
            has_sas_channel: false,
            vrs_descent_threshold_mps: 3.6,
        }),
        aero: AeroTables {
            wing_area_m2: 1.45,
            wing_span_m: 1.35,
            mean_chord_m: 1.05,
            cl_alpha_flap: Table2D::new("wd22_cl", alphas.clone(), flaps.clone(), cl_vals, ExtrapolationMode::Clamp).unwrap(),
            cd_alpha_flap: Table2D::new("wd22_cd", alphas.clone(), flaps, cd_vals, ExtrapolationMode::Clamp).unwrap(),
            cm_alpha: Table1D::new("wd22_cm", alphas, cm, ExtrapolationMode::Clamp).unwrap(),
            induced_drag_k: 0.1,
            mach_crit: 0.5,
            cl_da: 0.0,
            cm_de: 0.0,
            cn_dr: 0.0,
            cy_beta: -0.45,
            cl_beta: 0.0,
            cn_beta: 0.09,
            cl_p: -1.8,
            cm_q: -2.4,
            cn_r: -1.6,
            ground_effect_lift_boost: 0.22,
            gear_drag_delta_cd: 0.0,
            spoiler_drag_delta_cd: 0.0,
            spoiler_lift_delta_cl: 0.0,
            stall_alpha_deg: 25.0,
            flap_detents_deg: vec![],
            has_retractable_gear: false,
        },
        gear: helicopter_skid_gear(1.05, -0.95, 0.94, 1.15, 580.0),
        fuel: FuelSpec {
            left_capacity_kg: 52.0,
            right_capacity_kg: 32.0,
            aux_capacity_kg: 0.0,
            default_fraction: 0.78,
        },
        electrical: ElectricalSpec {
            bus_nominal_volts: 28.0,
            battery_capacity_ah: 18.0,
            alternator_max_amps: 50.0,
            avionics_load_amps: 8.0,
            lights_load_amps: 6.5,
        },
        limits: CockpitLimits {
            vs0_kt: 0.0,
            vs1_kt: 0.0,
            vr_kt: 0.0,
            vx_kt: 53.0,
            vy_kt: 60.0,
            vfe_kt: 85.0,
            vno_kt: 95.0,
            vne_kt: 102.0,
            max_g_pos: 2.5,
            max_g_neg: -0.5,
            cockpit_eye_body_m: DVec3::new(0.58, 0.24, -0.42),
            chase_distance_m: 13.5,
        },
        provenance: ProvenanceRecord {
            asset_id: "aircraft/wd22_sparrowhawk".into(),
            author: "Windward Deck Originals".into(),
            license: "MIT".into(),
            source_note: "Original light rotorcraft BEMT specification with low-inertia autorotation dynamics.".into(),
            reference_url: "https://github.com/JSBSim-Team/jsbsim".into(),
            spec_sha256: String::new(),
        },
    }
}

fn build_wd412_alpine() -> AircraftSpec {
    // Heavy twin-turbine utility/SAR helicopter: high rotor inertia, SAS-capable, mountain rescue hover performance
    let alphas = vec![-20.0, 0.0, 20.0];
    let flaps = vec![0.0, 1.0];
    let cl_vals = vec![0.0, 0.0, 0.04, 0.04, -0.03, -0.03];
    let cd_vals = vec![0.62, 0.62, 0.46, 0.46, 0.64, 0.64];
    let cm = vec![0.03, 0.0, -0.03];

    AircraftSpec {
        schema_version: ConfigVersion::default(),
        id: "wd412_alpine".into(),
        display_name: "WD-412 Alpine".into(),
        icao_type_designator: "B412".into(),
        family: AircraftFamily::UtilityRotorcraft,
        description: "Twin-turbine four-blade utility and mountain rescue helicopter with high rotor inertia and optional stability augmentation.".into(),
        mass: MassInertiaSpec {
            empty_mass_kg: 3_080.0,
            default_payload_kg: 1_150.0,
            max_takeoff_mass_kg: 5_398.0,
            ixx_kgm2: 6_200.0,
            iyy_kgm2: 21_500.0,
            izz_kgm2: 18_400.0,
            ixz_kgm2: 450.0,
            cg_offset_m: DVec3::new(0.0, 0.0, 0.0),
        },
        propulsion: PropulsionSpec {
            kind: EngineKind::TurboshaftRotor,
            engine_count: 2,
            max_power_watts: 1_340.0 * HP_TO_WATTS,
            max_static_thrust_n: 0.0,
            prop_diameter_m: 0.0,
            prop_efficiency_nominal: 0.0,
            max_fuel_flow_kgps: 0.145,
            spool_tau_s: 0.85,
            has_reverse_thrust: false,
            altitude_lapse_exp: 0.78,
            torque_reaction_factor: 1.0,
        },
        rotor: Some(RotorSpec {
            main_rotor_radius_m: 7.01,
            blade_count: 4,
            blade_chord_m: 0.36,
            nominal_rpm: 324.0,
            min_autorot_rpm: 270.0,
            max_overspeed_rpm: 356.0,
            rotor_inertia_kgm2: 4_850.0,
            blade_cd0: 0.0105,
            blade_lift_slope: 5.85,
            collective_min_deg: 1.5,
            collective_max_deg: 16.0,
            max_cyclic_tilt_deg: 8.5,
            tail_rotor_arm_m: 8.55,
            tail_rotor_max_thrust_n: 9_600.0,
            mast_offset_m: DVec3::new(0.0, 0.0, -1.95),
            flapping_stiffness_nm_rad: 24_000.0,
            has_sas_channel: true,
            vrs_descent_threshold_mps: 4.5,
        }),
        aero: AeroTables {
            wing_area_m2: 5.4,
            wing_span_m: 2.8,
            mean_chord_m: 1.9,
            cl_alpha_flap: Table2D::new("wd412_cl", alphas.clone(), flaps.clone(), cl_vals, ExtrapolationMode::Clamp).unwrap(),
            cd_alpha_flap: Table2D::new("wd412_cd", alphas.clone(), flaps, cd_vals, ExtrapolationMode::Clamp).unwrap(),
            cm_alpha: Table1D::new("wd412_cm", alphas, cm, ExtrapolationMode::Clamp).unwrap(),
            induced_drag_k: 0.1,
            mach_crit: 0.5,
            cl_da: 0.0,
            cm_de: 0.0,
            cn_dr: 0.0,
            cy_beta: -0.62,
            cl_beta: 0.0,
            cn_beta: 0.14,
            cl_p: -3.6,
            cm_q: -5.2,
            cn_r: -4.2,
            ground_effect_lift_boost: 0.20,
            gear_drag_delta_cd: 0.0,
            spoiler_drag_delta_cd: 0.0,
            spoiler_lift_delta_cl: 0.0,
            stall_alpha_deg: 25.0,
            flap_detents_deg: vec![],
            has_retractable_gear: false,
        },
        gear: helicopter_skid_gear(1.85, -1.65, 1.32, 1.55, 4_600.0),
        fuel: FuelSpec {
            left_capacity_kg: 490.0,
            right_capacity_kg: 490.0,
            aux_capacity_kg: 260.0,
            default_fraction: 0.70,
        },
        electrical: ElectricalSpec {
            bus_nominal_volts: 28.0,
            battery_capacity_ah: 52.0,
            alternator_max_amps: 300.0,
            avionics_load_amps: 34.0,
            lights_load_amps: 18.0,
        },
        limits: CockpitLimits {
            vs0_kt: 0.0,
            vs1_kt: 0.0,
            vr_kt: 0.0,
            vx_kt: 65.0,
            vy_kt: 75.0,
            vfe_kt: 115.0,
            vno_kt: 130.0,
            vne_kt: 140.0,
            max_g_pos: 2.8,
            max_g_neg: -0.5,
            cockpit_eye_body_m: DVec3::new(1.75, 0.42, -0.58),
            chase_distance_m: 22.0,
        },
        provenance: ProvenanceRecord {
            asset_id: "aircraft/wd412_alpine".into(),
            author: "Windward Deck Originals".into(),
            license: "MIT".into(),
            source_note: "Original twin-turbine utility rotorcraft model with high-inertia 4-blade rotor and SAS damping.".into(),
            reference_url: "https://github.com/JSBSim-Team/jsbsim".into(),
            spec_sha256: String::new(),
        },
    }
}
