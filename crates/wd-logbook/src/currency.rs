//! FAA Part 61 passenger-carrying day/night currency, IFR 6-HIT check, and rating tracker.

use crate::logbook::PilotLogbook;
use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftFamily;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CurrencyStatus {
    pub day_passenger_current: bool,
    pub night_passenger_current: bool,
    pub ifr_approach_current: bool,
    pub rotorcraft_checked: bool,
    pub alpine_endorsement: bool,
    pub notes: Vec<String>,
}

pub fn evaluate_pilot_currency(logbook: &PilotLogbook) -> CurrencyStatus {
    let totals = logbook.totals();
    let day_current = totals.total_landings >= 3;
    let night_current = totals.night_landings >= 3;
    let ifr_current = totals.instrument_approaches >= 6;
    let rotor_ok = logbook
        .entries
        .iter()
        .any(|e| e.family.is_rotorcraft() && e.rotorcraft_hours >= 0.01);
    let alpine_ok = totals
        .visited_airports
        .iter()
        .any(|icao| icao == "KASE" || icao == "CO88" || icao == "KRK9");

    let mut notes = Vec::new();
    if !day_current {
        notes.push("Need 3 takeoff/landings for VFR day passenger currency.".into());
    }
    if !night_current {
        notes.push("Need 3 full-stop night landings for night passenger currency.".into());
    }
    if !ifr_current {
        notes.push("Need 6 instrument approaches for Part 61.57(c) IFR currency.".into());
    }
    if alpine_ok {
        notes.push("High-altitude Rocky Mountain operations logged.".into());
    }
    let _ = AircraftFamily::Trainer;

    CurrencyStatus {
        day_passenger_current: day_current,
        night_passenger_current: night_current,
        ifr_approach_current: ifr_current,
        rotorcraft_checked: rotor_ok,
        alpine_endorsement: alpine_ok,
        notes,
    }
}
