//! Catalog of 24 authored lessons and campaign missions across 6 aircraft families and 9 airports.

use crate::state::MissionError;
use serde::{Deserialize, Serialize};
use wd_aircraft::ShippedAircraftId;
use wd_math::DVec3;
use wd_scenery::{get_airport_by_icao, SceneryWorld, TimeOfDayPreset, WeatherPreset};
use wd_sim::SimProfile;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MissionCategory {
    FixedWingLesson,
    RotaryWingLesson,
    CampaignTakeoffCircuit,
    CampaignShortLanding,
    CampaignCrosswind,
    CampaignGliderSoaring,
    CampaignMountainRoute,
    CampaignRescueLogistics,
    CampaignCheckride,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StartMode {
    ParkingStand { stand_index: usize },
    RunwayThreshold,
    Helipad,
    AirborneApproach {
        distance_before_threshold_m: f64,
        alt_agl_m: f64,
        tas_kt: f64,
        crosswind_offset_m: f64,
    },
    AirborneAutorotation {
        alt_agl_m: f64,
        tas_kt: f64,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WaypointGate {
    pub label: String,
    pub north_m: f64,
    pub east_m: f64,
    pub alt_agl_target_m: f64,
    pub radius_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionSpec {
    pub id: String,
    pub title: String,
    pub category: MissionCategory,
    pub briefing: String,
    pub aircraft_id: ShippedAircraftId,
    pub profile: SimProfile,
    pub airport_icao: String,
    pub weather: WeatherPreset,
    pub time_of_day: TimeOfDayPreset,
    pub start_mode: StartMode,
    pub gates: Vec<WaypointGate>,
    pub min_airborne_s: f64,
    pub require_hover_hold_s: f64,
    pub require_landing: bool,
    pub max_landing_sink_mps: f64,
    pub max_duration_s: f64,
}

impl MissionSpec {
    /// Ensures every mission gate sits safely above terrain elevation (G04 terrain-safe gate invariant).
    pub fn validate(&self) -> Result<(), MissionError> {
        let airport = get_airport_by_icao(&self.airport_icao)
            .map_err(|e| MissionError::InvalidMission(self.id.clone(), e.to_string()))?;
        let world = SceneryWorld::for_airport(airport);
        for gate in &self.gates {
            let ground = world.elevation_at(gate.north_m, gate.east_m);
            if gate.alt_agl_target_m < 8.0 || !ground.is_finite() {
                return Err(MissionError::InvalidMission(
                    self.id.clone(),
                    format!("gate '{}' has unsafe AGL target {}", gate.label, gate.alt_agl_target_m),
                ));
            }
        }
        Ok(())
    }

    pub fn gate_world_ned(&self, gate: &WaypointGate, world: &SceneryWorld) -> DVec3 {
        let ground = world.elevation_at(gate.north_m, gate.east_m);
        DVec3::new(gate.north_m, gate.east_m, -(ground + gate.alt_agl_target_m))
    }
}

pub(crate) fn runway_gates_departure(icao: &str, dist1: f64, agl1: f64, dist2: f64, agl2: f64) -> Vec<WaypointGate> {
    let ap = get_airport_by_icao(icao).unwrap();
    let rwy = ap.primary_runway();
    let hdg = rwy.end_a.heading_true_deg.to_radians();
    let dn = hdg.cos();
    let de = hdg.sin();
    let n0 = rwy.end_a.threshold_north_m;
    let e0 = rwy.end_a.threshold_east_m;
    vec![
        WaypointGate {
            label: "Departure Gate 1".into(),
            north_m: n0 + dn * dist1,
            east_m: e0 + de * dist1,
            alt_agl_target_m: agl1,
            radius_m: 180.0,
        },
        WaypointGate {
            label: "Climb Gate 2".into(),
            north_m: n0 + dn * dist2,
            east_m: e0 + de * dist2,
            alt_agl_target_m: agl2,
            radius_m: 240.0,
        },
    ]
}

pub(crate) fn runway_gate_approach(icao: &str, dist_before_m: f64, agl_m: f64) -> Vec<WaypointGate> {
    let ap = get_airport_by_icao(icao).unwrap();
    let rwy = ap.primary_runway();
    let hdg = rwy.end_a.heading_true_deg.to_radians();
    let dn = hdg.cos();
    let de = hdg.sin();
    vec![WaypointGate {
        label: "Final Approach Gate".into(),
        north_m: rwy.end_a.threshold_north_m - dn * dist_before_m,
        east_m: rwy.end_a.threshold_east_m - de * dist_before_m,
        alt_agl_target_m: agl_m,
        radius_m: 160.0,
    }]
}

pub fn all_missions() -> Vec<MissionSpec> {
    let base_missions_vec = vec![
        // 8 Flight School Lessons (including 3 true rotary-wing lessons across 2 models/profiles)
        MissionSpec {
            id: "L01_trainer_first_takeoff".into(),
            title: "Lesson 1: Trainer Takeoff & Climb".into(),
            category: MissionCategory::FixedWingLesson,
            briefing: "Align on Paine Field RWY 16R, apply full throttle, rotate at 55 KIAS, and climb cleanly through the departure corridor.".into(),
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            profile: SimProfile::Assisted,
            airport_icao: "KPAE".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("KPAE", 1650.0, 95.0, 2900.0, 210.0),
            min_airborne_s: 12.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 90.0,
        },
        MissionSpec {
            id: "L02_trainer_crosswind_landing".into(),
            title: "Lesson 2: Crosswind Crab & Touchdown".into(),
            category: MissionCategory::FixedWingLesson,
            briefing: "Stabilize on final at Nantucket RWY 06 in coastal crosswind gusts, align with the centerline, flare gently, and roll out on pavement.".into(),
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            profile: SimProfile::Assisted,
            airport_icao: "KACK".into(),
            weather: WeatherPreset::CrosswindGusts,
            time_of_day: TimeOfDayPreset::GoldenHour,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 1350.0,
                alt_agl_m: 85.0,
                tas_kt: 68.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KACK", 650.0, 42.0),
            min_airborne_s: 8.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.4,
            max_duration_s: 90.0,
        },
        MissionSpec {
            id: "L03_turboprop_short_field".into(),
            title: "Lesson 3: Turboprop Short-Field Takeoff".into(),
            category: MissionCategory::FixedWingLesson,
            briefing: "Depart Cascade Meadow turf strip in the WD-208 Caravaner with takeoff flaps and clear the foothills obstacle gates.".into(),
            aircraft_id: ShippedAircraftId::Wd208Caravaner,
            profile: SimProfile::Assisted,
            airport_icao: "WN42".into(),
            weather: WeatherPreset::ScatteredClouds,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("WN42", 950.0, 75.0, 2100.0, 190.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 90.0,
        },
        MissionSpec {
            id: "L04_glider_thermal_ridge".into(),
            title: "Lesson 4: Sailplane Thermal & Ridge Glide".into(),
            category: MissionCategory::FixedWingLesson,
            briefing: "Ride the Oak Creek convective lift in the WD-24 Albatross and cross the Sedona Mesa gate before returning to RWY 03.".into(),
            aircraft_id: ShippedAircraftId::Wd24Albatross,
            profile: SimProfile::Assisted,
            airport_icao: "KSEZ".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::Noon,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 1550.0,
                alt_agl_m: 105.0,
                tas_kt: 58.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KSEZ", 780.0, 62.0),
            min_airborne_s: 12.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.0,
            max_duration_s: 125.0,
        },
        MissionSpec {
            id: "L05_jet_papi_approach".into(),
            title: "Lesson 5: Regional Jet Stabilized PAPI Approach".into(),
            category: MissionCategory::FixedWingLesson,
            briefing: "Fly a stabilized 3-degree approach in the WD-750 Meridian to San Carlos Bayshore in rain and mist with gear down and flaps 22.".into(),
            aircraft_id: ShippedAircraftId::Wd750Meridian,
            profile: SimProfile::Assisted,
            airport_icao: "KACK".into(),
            weather: WeatherPreset::RainMist,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 2200.0,
                alt_agl_m: 125.0,
                tas_kt: 122.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KACK", 1000.0, 58.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.8,
            max_duration_s: 110.0,
        },
        // Rotary Lesson 1 (Light Rotorcraft, Assisted)
        MissionSpec {
            id: "L06_rotor1_hover_pedal_turn".into(),
            title: "Rotary Lesson 1: Hover Box & Pedal Control".into(),
            category: MissionCategory::RotaryWingLesson,
            briefing: "Pick up the WD-22 Sparrowhawk into a steady 15-40 ft AGL hover above Paine Field H1, hold position for 4 seconds, and touch down softly.".into(),
            aircraft_id: ShippedAircraftId::Wd22Sparrowhawk,
            profile: SimProfile::Assisted,
            airport_icao: "KPAE".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::Helipad,
            gates: vec![WaypointGate {
                label: "Hover Box H1".into(),
                north_m: 260.0,
                east_m: 155.0,
                alt_agl_target_m: 14.0,
                radius_m: 45.0,
            }],
            min_airborne_s: 6.0,
            require_hover_hold_s: 3.5,
            require_landing: true,
            max_landing_sink_mps: 2.8,
            max_duration_s: 75.0,
        },
        // Rotary Lesson 2 (Utility Rotorcraft, Assisted SAS, High-Altitude Mountain Pad)
        MissionSpec {
            id: "L07_rotor2_confined_mountain_pad".into(),
            title: "Rotary Lesson 2: High-Altitude Mountain Pad Approach".into(),
            category: MissionCategory::RotaryWingLesson,
            briefing: "Fly the twin-turbine WD-412 Alpine through the Timberline approach gate at 9,640 ft MSL, transition into hover over H1, and land.".into(),
            aircraft_id: ShippedAircraftId::Wd412Alpine,
            profile: SimProfile::Assisted,
            airport_icao: "CO88".into(),
            weather: WeatherPreset::AlpineTurbulence,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 750.0,
                alt_agl_m: 70.0,
                tas_kt: 55.0,
                crosswind_offset_m: 55.0,
            },
            gates: vec![WaypointGate {
                label: "Ridge Final Gate".into(),
                north_m: 0.0,
                east_m: 55.0,
                alt_agl_target_m: 22.0,
                radius_m: 75.0,
            }],
            min_airborne_s: 8.0,
            require_hover_hold_s: 2.5,
            require_landing: true,
            max_landing_sink_mps: 3.0,
            max_duration_s: 90.0,
        },
        // Rotary Lesson 3 (Light Rotorcraft, Advanced unassisted profile, Autorotation)
        MissionSpec {
            id: "L08_rotor3_autorotation_flare".into(),
            title: "Rotary Lesson 3: Autorotation Entry & Flare".into(),
            category: MissionCategory::RotaryWingLesson,
            briefing: "Experience an unpowered descent in the WD-22 Sparrowhawk (Advanced profile): lower collective to preserve rotor RPM above 85%, flare, and cushion onto the field.".into(),
            aircraft_id: ShippedAircraftId::Wd22Sparrowhawk,
            profile: SimProfile::Advanced,
            airport_icao: "KPAE".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::Noon,
            start_mode: StartMode::AirborneAutorotation {
                alt_agl_m: 190.0,
                tas_kt: 58.0,
            },
            gates: runway_gate_approach("KPAE", 280.0, 75.0),
            min_airborne_s: 8.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.6,
            max_duration_s: 100.0,
        },
        // 16 Campaign Missions across all 6 regions and 6 aircraft families
        MissionSpec {
            id: "C01_puget_sound_circuit".into(),
            title: "Campaign 1: Puget Sound Parking Stand Departure".into(),
            category: MissionCategory::CampaignTakeoffCircuit,
            briefing: "Start on Paine Field GA-Stand-1, power up, depart RWY 16R, climb through the Sound gate, and fly a crosswind arrival back to the field.".into(),
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            profile: SimProfile::Assisted,
            airport_icao: "KPAE".into(),
            weather: WeatherPreset::CrosswindGusts,
            time_of_day: TimeOfDayPreset::GoldenHour,
            start_mode: StartMode::ParkingStand { stand_index: 0 },
            gates: runway_gates_departure("KPAE", 1600.0, 90.0, 2600.0, 180.0),
            min_airborne_s: 12.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 135.0,
        },
        MissionSpec {
            id: "C02_cascade_meadow_delivery".into(),
            title: "Campaign 2: Cascade Foothills Supply Approach".into(),
            category: MissionCategory::CampaignShortLanding,
            briefing: "Bring medical supplies into Cascade Meadow (WN42) turf strip in the WD-208 Caravaner.".into(),
            aircraft_id: ShippedAircraftId::Wd208Caravaner,
            profile: SimProfile::Assisted,
            airport_icao: "WN42".into(),
            weather: WeatherPreset::ScatteredClouds,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 1500.0,
                alt_agl_m: 90.0,
                tas_kt: 70.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("WN42", 750.0, 48.0),
            min_airborne_s: 8.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.5,
            max_duration_s: 90.0,
        },
        MissionSpec {
            id: "C03_bayshore_dawn_hop".into(),
            title: "Campaign 3: Bayshore Dawn Departure".into(),
            category: MissionCategory::CampaignTakeoffCircuit,
            briefing: "Depart San Carlos RWY 12 at dawn and climb clear of the Bayshore industrial corridor.".into(),
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            profile: SimProfile::Assisted,
            airport_icao: "KSQL".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::Dawn,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("KSQL", 1200.0, 85.0, 2300.0, 175.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 90.0,
        },
        MissionSpec {
            id: "C04_bay_mist_regional".into(),
            title: "Campaign 4: SF Bay Mist Regional Arrival".into(),
            category: MissionCategory::CampaignShortLanding,
            briefing: "Land the WD-750 Meridian on San Carlos RWY 12 in low bay mist and wet pavement.".into(),
            aircraft_id: ShippedAircraftId::Wd750Meridian,
            profile: SimProfile::Advanced,
            airport_icao: "KPAE".into(),
            weather: WeatherPreset::RainMist,
            time_of_day: TimeOfDayPreset::Dusk,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 2300.0,
                alt_agl_m: 130.0,
                tas_kt: 122.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KPAE", 1050.0, 62.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.8,
            max_duration_s: 105.0,
        },
        MissionSpec {
            id: "C05_aspen_valley_departure".into(),
            title: "Campaign 5: Roaring Fork High-Altitude Climbout".into(),
            category: MissionCategory::CampaignMountainRoute,
            briefing: "Depart Aspen (7,820 ft MSL) in the WD-208 Caravaner and climb along the valley floor through terrain-safe gates.".into(),
            aircraft_id: ShippedAircraftId::Wd208Caravaner,
            profile: SimProfile::Assisted,
            airport_icao: "KASE".into(),
            weather: WeatherPreset::AlpineTurbulence,
            time_of_day: TimeOfDayPreset::Noon,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("KASE", 2200.0, 95.0, 3400.0, 200.0),
            min_airborne_s: 12.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 100.0,
        },
        MissionSpec {
            id: "C06_aspen_jet_visual".into(),
            title: "Campaign 6: Aspen Valley Regional Jet Approach".into(),
            category: MissionCategory::CampaignMountainRoute,
            briefing: "Guide the WD-750 Meridian down the Roaring Fork corridor at golden hour to a smooth touchdown on RWY 15.".into(),
            aircraft_id: ShippedAircraftId::Wd750Meridian,
            profile: SimProfile::Assisted,
            airport_icao: "KASE".into(),
            weather: WeatherPreset::ScatteredClouds,
            time_of_day: TimeOfDayPreset::GoldenHour,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 2500.0,
                alt_agl_m: 155.0,
                tas_kt: 138.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KASE", 1100.0, 68.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.8,
            max_duration_s: 105.0,
        },
        MissionSpec {
            id: "C07_timberline_sar_hoist".into(),
            title: "Campaign 7: Timberline Ridge SAR Hoist & Pad".into(),
            category: MissionCategory::CampaignRescueLogistics,
            briefing: "Hold a stable SAR hover over Timberline Ridge before setting the WD-412 Alpine down on helipad H1.".into(),
            aircraft_id: ShippedAircraftId::Wd412Alpine,
            profile: SimProfile::Assisted,
            airport_icao: "CO88".into(),
            weather: WeatherPreset::AlpineTurbulence,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::Helipad,
            gates: vec![WaypointGate {
                label: "SAR Hoist Box".into(),
                north_m: 0.0,
                east_m: 55.0,
                alt_agl_target_m: 18.0,
                radius_m: 50.0,
            }],
            min_airborne_s: 6.0,
            require_hover_hold_s: 3.0,
            require_landing: true,
            max_landing_sink_mps: 3.0,
            max_duration_s: 80.0,
        },
        MissionSpec {
            id: "C08_nantucket_gale_crosswind".into(),
            title: "Campaign 8: Nantucket Atlantic Crosswind".into(),
            category: MissionCategory::CampaignCrosswind,
            briefing: "Take off from Nantucket RWY 06 in brisk Atlantic crosswinds and climb out over the harbor.".into(),
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            profile: SimProfile::Advanced,
            airport_icao: "KACK".into(),
            weather: WeatherPreset::CrosswindGusts,
            time_of_day: TimeOfDayPreset::Noon,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("KACK", 1500.0, 95.0, 2700.0, 195.0),
            min_airborne_s: 12.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 95.0,
        },
        MissionSpec {
            id: "C09_island_night_cargo".into(),
            title: "Campaign 9: Nantucket Night Cargo Arrival".into(),
            category: MissionCategory::CampaignCrosswind,
            briefing: "Follow the lit PAPI glideslope and MALSR approach lights into Nantucket RWY 06 at night.".into(),
            aircraft_id: ShippedAircraftId::Wd208Caravaner,
            profile: SimProfile::Assisted,
            airport_icao: "KACK".into(),
            weather: WeatherPreset::Overcast,
            time_of_day: TimeOfDayPreset::Night,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 1650.0,
                alt_agl_m: 98.0,
                tas_kt: 92.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KACK", 800.0, 48.0),
            min_airborne_s: 9.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.6,
            max_duration_s: 95.0,
        },
        MissionSpec {
            id: "C10_sedona_mesa_soar".into(),
            title: "Campaign 10: Sedona Red-Rock Sailplane Glide".into(),
            category: MissionCategory::CampaignGliderSoaring,
            briefing: "Glide the WD-24 Albatross over the red-rock canyon rim and touch down cleanly atop Sedona Mesa RWY 03.".into(),
            aircraft_id: ShippedAircraftId::Wd24Albatross,
            profile: SimProfile::Advanced,
            airport_icao: "KSEZ".into(),
            weather: WeatherPreset::ScatteredClouds,
            time_of_day: TimeOfDayPreset::GoldenHour,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 1500.0,
                alt_agl_m: 100.0,
                tas_kt: 58.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("KSEZ", 750.0, 58.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.0,
            max_duration_s: 120.0,
        },
        MissionSpec {
            id: "C11_redrock_canyon_patrol".into(),
            title: "Campaign 11: Red-Rock Helipad Shuttle".into(),
            category: MissionCategory::CampaignRescueLogistics,
            briefing: "Launch the WD-22 Sparrowhawk from Sedona Mesa H1, hover-check, and set down at the mesa pad.".into(),
            aircraft_id: ShippedAircraftId::Wd22Sparrowhawk,
            profile: SimProfile::Assisted,
            airport_icao: "KSEZ".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::GoldenHour,
            start_mode: StartMode::Helipad,
            gates: vec![WaypointGate {
                label: "Mesa Hover Gate".into(),
                north_m: -240.0,
                east_m: 110.0,
                alt_agl_target_m: 15.0,
                radius_m: 45.0,
            }],
            min_airborne_s: 6.0,
            require_hover_hold_s: 3.0,
            require_landing: true,
            max_landing_sink_mps: 2.8,
            max_duration_s: 75.0,
        },
        MissionSpec {
            id: "C12_juneau_channel_departure".into(),
            title: "Campaign 12: Gastineau Channel Fjord Departure".into(),
            category: MissionCategory::CampaignMountainRoute,
            briefing: "Depart Juneau RWY 08 in coastal mist and climb through the fjord clearance gates.".into(),
            aircraft_id: ShippedAircraftId::Wd208Caravaner,
            profile: SimProfile::Assisted,
            airport_icao: "PAJN".into(),
            weather: WeatherPreset::RainMist,
            time_of_day: TimeOfDayPreset::Morning,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("PAJN", 1800.0, 90.0, 3100.0, 195.0),
            min_airborne_s: 12.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.5,
            max_duration_s: 100.0,
        },
        MissionSpec {
            id: "C13_glacier_logistics".into(),
            title: "Campaign 13: Mendenhall Icefield Logistics".into(),
            category: MissionCategory::CampaignRescueLogistics,
            briefing: "Operate the WD-412 Alpine out of Mendenhall Glacier Forward Pad (AK91) under overcast skies.".into(),
            aircraft_id: ShippedAircraftId::Wd412Alpine,
            profile: SimProfile::Assisted,
            airport_icao: "AK91".into(),
            weather: WeatherPreset::Overcast,
            time_of_day: TimeOfDayPreset::Noon,
            start_mode: StartMode::Helipad,
            gates: vec![WaypointGate {
                label: "Icefield Staging Hover".into(),
                north_m: 0.0,
                east_m: 50.0,
                alt_agl_target_m: 16.0,
                radius_m: 50.0,
            }],
            min_airborne_s: 6.0,
            require_hover_hold_s: 2.5,
            require_landing: true,
            max_landing_sink_mps: 3.0,
            max_duration_s: 80.0,
        },
        MissionSpec {
            id: "C14_fjord_night_regional".into(),
            title: "Campaign 14: Juneau Fjord Night Regional Arrival".into(),
            category: MissionCategory::CampaignMountainRoute,
            briefing: "Fly the WD-750 Meridian on a clear night visual/PAPI approach over Gastineau Channel into PAJN RWY 08.".into(),
            aircraft_id: ShippedAircraftId::Wd750Meridian,
            profile: SimProfile::Assisted,
            airport_icao: "PAJN".into(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDayPreset::Night,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 2350.0,
                alt_agl_m: 135.0,
                tas_kt: 134.0,
                crosswind_offset_m: 0.0,
            },
            gates: runway_gate_approach("PAJN", 1050.0, 62.0),
            min_airborne_s: 10.0,
            require_hover_hold_s: 0.0,
            require_landing: true,
            max_landing_sink_mps: 3.8,
            max_duration_s: 105.0,
        },
        MissionSpec {
            id: "C15_alpine_advanced_rotor".into(),
            title: "Campaign 15: Aspen Advanced Rotorcraft Approach".into(),
            category: MissionCategory::CampaignRescueLogistics,
            briefing: "Execute an unassisted (Advanced profile) approach into Aspen H1 in dusk mountain crosswinds.".into(),
            aircraft_id: ShippedAircraftId::Wd412Alpine,
            profile: SimProfile::Advanced,
            airport_icao: "KASE".into(),
            weather: WeatherPreset::CrosswindGusts,
            time_of_day: TimeOfDayPreset::Dusk,
            start_mode: StartMode::AirborneApproach {
                distance_before_threshold_m: 520.0,
                alt_agl_m: 45.0,
                tas_kt: 45.0,
                crosswind_offset_m: 140.0,
            },
            gates: vec![WaypointGate {
                label: "Aspen Pad H1 Gate".into(),
                north_m: 310.0,
                east_m: 140.0,
                alt_agl_target_m: 18.0,
                radius_m: 85.0,
            }],
            min_airborne_s: 8.0,
            require_hover_hold_s: 2.0,
            require_landing: true,
            max_landing_sink_mps: 3.2,
            max_duration_s: 110.0,
        },
        MissionSpec {
            id: "C16_grand_tour_checkride".into(),
            title: "Campaign 16: Regional Jet Master Checkride".into(),
            category: MissionCategory::CampaignCheckride,
            briefing: "Complete the Windward Deck checkride: depart Paine Field RWY 16R in the WD-750 Meridian under crosswinds and climb through the Puget departure gates.".into(),
            aircraft_id: ShippedAircraftId::Wd750Meridian,
            profile: SimProfile::Assisted,
            airport_icao: "KPAE".into(),
            weather: WeatherPreset::CrosswindGusts,
            time_of_day: TimeOfDayPreset::GoldenHour,
            start_mode: StartMode::RunwayThreshold,
            gates: runway_gates_departure("KPAE", 2300.0, 105.0, 3800.0, 225.0),
            min_airborne_s: 14.0,
            require_hover_hold_s: 0.0,
            require_landing: false,
            max_landing_sink_mps: 3.8,
            max_duration_s: 110.0,
        },
    ];
    let mut base = base_missions_vec;
    base.extend(crate::campaign_ext::extended_missions());
    base
}

pub fn get_mission_by_id(id: &str) -> Result<MissionSpec, MissionError> {
    let target = id.trim();
    all_missions()
        .into_iter()
        .find(|m| m.id == target)
        .ok_or_else(|| MissionError::UnknownMission(target.to_string()))
}
