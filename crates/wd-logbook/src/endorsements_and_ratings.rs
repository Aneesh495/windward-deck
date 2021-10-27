//! Pilot Endorsements, Type Ratings, and Qualification Eligibility Auditor evaluated against `PilotLogbook`.

use crate::logbook::{LogbookTotals, PilotLogbook};
use serde::{Deserialize, Serialize};
use wd_aircraft::AircraftFamily;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EndorsementKind {
    CrosswindSoloProficiency,
    ComplexAndHighPerformance,
    MountainBackcountryBush,
    TurbinePropTransition,
    RegionalJetTypeRating,
    RotorcraftAlpineHover,
    InstrumentFlightProficiency,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EndorsementStatus {
    pub endorsement: EndorsementKind,
    pub earned: bool,
    pub requirement_summary: String,
    pub observed_progress: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PilotQualificationsReport {
    pub pilot_name: String,
    pub chain_verified: bool,
    pub totals: LogbookTotals,
    pub endorsements: Vec<EndorsementStatus>,
    pub earned_count: usize,
}

/// Audits pilot logbook totals, aircraft family experience, crosswind landings,
/// and instrument approach counts against Windward Deck qualification standards.
pub fn evaluate_pilot_qualifications(logbook: &PilotLogbook) -> PilotQualificationsReport {
    let chain_verified = logbook.verify_hash_chain().is_ok();
    let totals = logbook.totals();

    let max_xwind = logbook
        .entries
        .iter()
        .map(|e| e.max_crosswind_kt)
        .fold(0.0_f64, f64::max);
    let mtn_airports = logbook
        .entries
        .iter()
        .filter(|e| matches!(e.arrival_icao.as_str(), "KASE" | "CO88" | "KSEZ" | "AK91" | "PAJN"))
        .count();
    let jet_hours: f64 = logbook
        .entries
        .iter()
        .filter(|e| e.family == AircraftFamily::RegionalJet)
        .map(|e| e.duration_hours)
        .sum();
    let tp_hours: f64 = logbook
        .entries
        .iter()
        .filter(|e| e.family == AircraftFamily::Turboprop)
        .map(|e| e.duration_hours)
        .sum();

    let items = vec![
        EndorsementStatus {
            endorsement: EndorsementKind::CrosswindSoloProficiency,
            earned: chain_verified && max_xwind >= 10.0 && totals.total_landings >= 3,
            requirement_summary: ">= 3 landings and >= 10 kt demonstrated crosswind".into(),
            observed_progress: format!("{} landings, max {:.1} kt crosswind", totals.total_landings, max_xwind),
        },
        EndorsementStatus {
            endorsement: EndorsementKind::ComplexAndHighPerformance,
            earned: chain_verified && (totals.turbine_hours >= 1.0 || totals.pic_hours >= 5.0),
            requirement_summary: ">= 1.0 hr turbine/complex or >= 5.0 hr PIC".into(),
            observed_progress: format!("{:.2} hr turbine, {:.2} hr PIC", totals.turbine_hours, totals.pic_hours),
        },
        EndorsementStatus {
            endorsement: EndorsementKind::MountainBackcountryBush,
            earned: chain_verified && mtn_airports >= 2,
            requirement_summary: ">= 2 mountain/backcountry arrivals (KASE, CO88, KSEZ, AK91, PAJN)".into(),
            observed_progress: format!("{} mountain arrivals", mtn_airports),
        },
        EndorsementStatus {
            endorsement: EndorsementKind::TurbinePropTransition,
            earned: chain_verified && tp_hours >= 0.8,
            requirement_summary: ">= 0.8 hr turboprop logbook time".into(),
            observed_progress: format!("{:.2} hr turboprop", tp_hours),
        },
        EndorsementStatus {
            endorsement: EndorsementKind::RegionalJetTypeRating,
            earned: chain_verified && jet_hours >= 1.0 && totals.instrument_approaches >= 1,
            requirement_summary: ">= 1.0 hr regional jet + >= 1 instrument approach".into(),
            observed_progress: format!("{:.2} hr jet, {} approaches", jet_hours, totals.instrument_approaches),
        },
        EndorsementStatus {
            endorsement: EndorsementKind::RotorcraftAlpineHover,
            earned: chain_verified && totals.rotorcraft_hours >= 0.5,
            requirement_summary: ">= 0.5 hr rotorcraft flight time".into(),
            observed_progress: format!("{:.2} hr rotorcraft", totals.rotorcraft_hours),
        },
        EndorsementStatus {
            endorsement: EndorsementKind::InstrumentFlightProficiency,
            earned: chain_verified && totals.instrument_approaches >= 2,
            requirement_summary: ">= 2 logged instrument approaches".into(),
            observed_progress: format!("{} approaches logged", totals.instrument_approaches),
        },
    ];

    let earned_count = items.iter().filter(|i| i.earned).count();
    PilotQualificationsReport {
        pilot_name: logbook.pilot_name.clone(),
        chain_verified,
        totals,
        endorsements: items,
        earned_count,
    }
}
