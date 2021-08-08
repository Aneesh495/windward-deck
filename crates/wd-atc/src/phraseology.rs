//! FAA-aligned Tower, Ground, Clearance Delivery, Approach, and CTAF radio phraseology.

use crate::traffic::{PatternLeg, TrafficPatternManager};
use serde::{Deserialize, Serialize};
use wd_scenery::{AirportSpec, WeatherCondition};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AtcFacility {
    ClearanceDelivery,
    Ground,
    Tower,
    Approach,
    CtafAdvisory,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlightRules {
    Vfr,
    Ifr,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClearanceKind {
    TaxiToRunway,
    HoldShort,
    LineUpAndWait,
    ClearedForTakeoff,
    ClearedToLand,
    GoAround,
    VfrFlightFollowing,
    IfrClearance,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AtcInstruction {
    pub facility: AtcFacility,
    pub callsign: String,
    pub clearance: ClearanceKind,
    pub frequency_mhz: f64,
    pub runway_designator: String,
    pub spoken_text: String,
    pub pilot_readback: String,
}

#[derive(Debug, Clone)]
pub struct AtcController {
    pub airport: AirportSpec,
    pub callsign: String,
    pub atis_letter: String,
    pub radio_log: Vec<AtcInstruction>,
}

impl AtcController {
    pub fn new(airport: AirportSpec, callsign: impl Into<String>, atis_letter: impl Into<String>) -> Self {
        Self {
            airport,
            callsign: callsign.into(),
            atis_letter: atis_letter.into(),
            radio_log: Vec::new(),
        }
    }

    pub fn active_runway_designator(&self, weather: &WeatherCondition) -> String {
        let mut best_des = self.airport.primary_runway().end_a.designator.clone();
        let mut best_hw = f64::NEG_INFINITY;
        for rwy in &self.airport.runways {
            for end in [&rwy.end_a, &rwy.end_b] {
                let hw = (end.heading_true_deg - weather.wind.surface_from_deg)
                    .to_radians()
                    .cos();
                if hw > best_hw {
                    best_hw = hw;
                    best_des = end.designator.clone();
                }
            }
        }
        best_des
    }

    pub fn request_taxi(&mut self, weather: &WeatherCondition) -> AtcInstruction {
        let rwy = self.active_runway_designator(weather);
        let freqs = wd_nav::radio_frequencies_for_airport(&self.airport.icao);
        let msg = format!(
            "{} Ground, {}, runway {}, taxi via Alpha, hold short runway {}, altimeter {:.2}.",
            self.airport.name,
            self.callsign,
            rwy,
            rwy,
            (weather.atmosphere.sea_level_pressure_pa / wd_math::PA_PER_INHG)
        );
        let readback = format!(
            "Runway {}, taxi via Alpha, hold short runway {}, {}.",
            rwy, rwy, self.callsign
        );
        let inst = AtcInstruction {
            facility: AtcFacility::Ground,
            callsign: self.callsign.clone(),
            clearance: ClearanceKind::TaxiToRunway,
            frequency_mhz: freqs.ground_mhz,
            runway_designator: rwy,
            spoken_text: msg,
            pilot_readback: readback,
        };
        self.radio_log.push(inst.clone());
        inst
    }

    pub fn request_takeoff_clearance(
        &mut self,
        weather: &WeatherCondition,
        traffic: &TrafficPatternManager,
    ) -> AtcInstruction {
        let rwy = self.active_runway_designator(weather);
        let freqs = wd_nav::radio_frequencies_for_airport(&self.airport.icao);
        let wind_dir = (weather.wind.surface_from_deg.round() as i32).rem_euclid(360);
        let wind_kt = (weather.wind.surface_speed_mps * wd_math::MPS_TO_KT).round() as i32;

        let final_occupied = traffic
            .traffic
            .iter()
            .any(|t| t.leg == PatternLeg::Final && t.distance_to_threshold_m < 2400.0);

        let (kind, spoken, readback) = if final_occupied {
            (
                ClearanceKind::HoldShort,
                format!(
                    "{} Tower, {}, traffic on short final, hold short runway {}.",
                    self.airport.name, self.callsign, rwy
                ),
                format!("Holding short runway {}, {}.", rwy, self.callsign),
            )
        } else {
            (
                ClearanceKind::ClearedForTakeoff,
                format!(
                    "{} Tower, {}, wind {:03} at {}, runway {}, cleared for takeoff.",
                    self.airport.name, self.callsign, wind_dir, wind_kt, rwy
                ),
                format!("Cleared for takeoff runway {}, {}.", rwy, self.callsign),
            )
        };

        let inst = AtcInstruction {
            facility: AtcFacility::Tower,
            callsign: self.callsign.clone(),
            clearance: kind,
            frequency_mhz: freqs.tower_mhz,
            runway_designator: rwy,
            spoken_text: spoken,
            pilot_readback: readback,
        };
        self.radio_log.push(inst.clone());
        inst
    }

    pub fn request_landing_clearance(
        &mut self,
        weather: &WeatherCondition,
        traffic: &TrafficPatternManager,
        own_runway_incursion: bool,
    ) -> AtcInstruction {
        let rwy = self.active_runway_designator(weather);
        let freqs = wd_nav::radio_frequencies_for_airport(&self.airport.icao);
        let wind_dir = (weather.wind.surface_from_deg.round() as i32).rem_euclid(360);
        let wind_kt = (weather.wind.surface_speed_mps * wd_math::MPS_TO_KT).round() as i32;

        let (kind, spoken, readback) = if own_runway_incursion
            || traffic
                .traffic
                .iter()
                .any(|t| t.leg == PatternLeg::Upwind && t.distance_to_threshold_m < 900.0)
        {
            (
                ClearanceKind::GoAround,
                format!(
                    "{}, go around, traffic on runway {}, climb and maintain pattern altitude.",
                    self.callsign, rwy
                ),
                format!("Going around, {}.", self.callsign),
            )
        } else {
            (
                ClearanceKind::ClearedToLand,
                format!(
                    "{}, wind {:03} at {}, runway {}, cleared to land.",
                    self.callsign, wind_dir, wind_kt, rwy
                ),
                format!("Cleared to land runway {}, {}.", rwy, self.callsign),
            )
        };

        let inst = AtcInstruction {
            facility: AtcFacility::Tower,
            callsign: self.callsign.clone(),
            clearance: kind,
            frequency_mhz: freqs.tower_mhz,
            runway_designator: rwy,
            spoken_text: spoken,
            pilot_readback: readback,
        };
        self.radio_log.push(inst.clone());
        inst
    }

    pub fn issue_ifr_clearance(
        &mut self,
        dest_icao: &str,
        cruise_alt_ft: f64,
        squawk: u16,
    ) -> AtcInstruction {
        let freqs = wd_nav::radio_frequencies_for_airport(&self.airport.icao);
        let spoken = format!(
            "{} Clearance, {}, cleared to {} airport as filed, maintain {:.0} feet, departure frequency {:.2}, squawk {:04}.",
            self.airport.name, self.callsign, dest_icao, cruise_alt_ft, freqs.approach_mhz, squawk
        );
        let readback = format!(
            "Cleared to {} as filed, maintain {:.0}, squawk {:04}, {}.",
            dest_icao, cruise_alt_ft, squawk, self.callsign
        );
        let inst = AtcInstruction {
            facility: AtcFacility::ClearanceDelivery,
            callsign: self.callsign.clone(),
            clearance: ClearanceKind::IfrClearance,
            frequency_mhz: freqs.ground_mhz,
            runway_designator: self.airport.primary_runway().end_a.designator.clone(),
            spoken_text: spoken,
            pilot_readback: readback,
        };
        self.radio_log.push(inst.clone());
        inst
    }
}
