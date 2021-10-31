//! Dynamic custom sortie and cross-country ferry mission builder projecting
//! departure, climb, cruise intercept, and circuit recovery gates cleanly above terrain.

use crate::catalog::{MissionCategory, MissionSpec, StartMode, WaypointGate};
use crate::state::MissionError;
use wd_aircraft::ShippedAircraftId;
use wd_math::M_TO_NM;
use wd_scenery::{get_airport_by_icao, TimeOfDayPreset, WeatherPreset};
use wd_sim::SimProfile;

#[derive(Debug, Clone, PartialEq)]
pub struct CustomSortieRequest {
    pub title: String,
    pub aircraft_id: ShippedAircraftId,
    pub departure_icao: String,
    pub weather: WeatherPreset,
    pub time_of_day: TimeOfDayPreset,
    pub cruise_agl_m: f64,
    pub circuit_radius_m: f64,
    pub profile: SimProfile,
}

impl Default for CustomSortieRequest {
    fn default() -> Self {
        Self {
            title: "Custom Regional Circuit & Approach".into(),
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            departure_icao: "KPAE".into(),
            weather: WeatherPreset::ScatteredClouds,
            time_of_day: TimeOfDayPreset::GoldenHour,
            cruise_agl_m: 350.0,
            circuit_radius_m: 2200.0,
            profile: SimProfile::Assisted,
        }
    }
}

/// Synthesizes a terrain-validated multi-gate sortie mission around a chosen catalog airport.
pub fn build_custom_circuit_mission(req: &CustomSortieRequest) -> Result<MissionSpec, MissionError> {
    let ap = get_airport_by_icao(&req.departure_icao)
        .map_err(|e| MissionError::InvalidMission("CUSTOM_CIRCUIT".into(), e.to_string()))?;
    let rwy = ap.primary_runway();
    let hdg_rad = rwy.end_a.heading_true_deg.to_radians();
    let dn = hdg_rad.cos();
    let de = hdg_rad.sin();
    // Crosswind left offset unit vector
    let ln = -de;
    let le = dn;

    let agl = req.cruise_agl_m.clamp(80.0, 2500.0);
    let rad = req.circuit_radius_m.clamp(900.0, 8000.0);
    let gates = if req.aircraft_id.build().family.is_rotorcraft() {
        let pad = ap
            .helipads
            .first()
            .map(|h| (h.north_m, h.east_m))
            .unwrap_or((rwy.end_a.threshold_north_m, rwy.end_a.threshold_east_m));
        vec![
            WaypointGate {
                label: "Helipad Lift & Pedal Check".into(),
                north_m: pad.0 + dn * 220.0,
                east_m: pad.1 + de * 220.0,
                alt_agl_target_m: (agl * 0.25).max(30.0),
                radius_m: 120.0,
            },
            WaypointGate {
                label: "Downwind Orbit Check".into(),
                north_m: pad.0 + dn * 650.0 + ln * 450.0,
                east_m: pad.1 + de * 650.0 + le * 450.0,
                alt_agl_target_m: (agl * 0.45).max(55.0),
                radius_m: 160.0,
            },
            WaypointGate {
                label: "Approach Termination Gate".into(),
                north_m: pad.0 + dn * 120.0,
                east_m: pad.1 + de * 120.0,
                alt_agl_target_m: 24.0,
                radius_m: 95.0,
            },
        ]
    } else {
        vec![
            WaypointGate {
                label: format!("{} Upwind Climb", rwy.end_a.designator),
                north_m: rwy.end_a.threshold_north_m + dn * (rwy.length_m + 1400.0),
                east_m: rwy.end_a.threshold_east_m + de * (rwy.length_m + 1400.0),
                alt_agl_target_m: (agl * 0.65).max(120.0),
                radius_m: 320.0,
            },
            WaypointGate {
                label: "Left Crosswind Leg".into(),
                north_m: rwy.end_a.threshold_north_m + dn * (rwy.length_m + rad) + ln * (rad * 0.75),
                east_m: rwy.end_a.threshold_east_m + de * (rwy.length_m + rad) + le * (rad * 0.75),
                alt_agl_target_m: agl,
                radius_m: 360.0,
            },
            WaypointGate {
                label: "Downwind Abeam Threshold".into(),
                north_m: rwy.end_a.threshold_north_m + ln * (rad * 0.85),
                east_m: rwy.end_a.threshold_east_m + le * (rad * 0.85),
                alt_agl_target_m: agl,
                radius_m: 380.0,
            },
            WaypointGate {
                label: "Short Final Corridor".into(),
                north_m: rwy.end_a.threshold_north_m - dn * 950.0,
                east_m: rwy.end_a.threshold_east_m - de * 950.0,
                alt_agl_target_m: 75.0,
                radius_m: 260.0,
            },
        ]
    };

    let spec_data = req.aircraft_id.build();
    let is_rotor = spec_data.family.is_rotorcraft();
    let start_mode = if is_rotor {
        StartMode::Helipad
    } else if !ap.parking_stands.is_empty() {
        StartMode::ParkingStand { stand_index: 0 }
    } else {
        StartMode::RunwayThreshold
    };

    let total_circuit_nm: f64 = gates
        .windows(2)
        .map(|w| (w[0].north_m - w[1].north_m).hypot(w[0].east_m - w[1].east_m) * M_TO_NM)
        .sum();

    let mission = MissionSpec {
        id: format!("CUSTOM_{}_{}", req.departure_icao, req.aircraft_id.as_str()),
        title: req.title.clone(),
        category: if is_rotor {
            MissionCategory::RotaryWingLesson
        } else {
            MissionCategory::CampaignTakeoffCircuit
        },
        briefing: format!(
            "Custom circuit sortie at {} ({:.1} NM legs) in {}.",
            ap.icao, total_circuit_nm, spec_data.display_name
        ),
        aircraft_id: req.aircraft_id,
        profile: req.profile,
        airport_icao: ap.icao,
        weather: req.weather,
        time_of_day: req.time_of_day,
        start_mode,
        gates,
        min_airborne_s: 15.0,
        require_hover_hold_s: if is_rotor { 4.0 } else { 0.0 },
        require_landing: true,
        max_landing_sink_mps: 3.1,
        max_duration_s: 180.0,
    };
    mission.validate()?;
    Ok(mission)
}
