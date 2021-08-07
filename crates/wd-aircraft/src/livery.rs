//! Shipped aircraft paint liveries, tail registration codes, and cockpit placard metadata.

use crate::schema::AircraftSpec;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AircraftLivery {
    pub livery_id: String,
    pub aircraft_id: String,
    pub registration: String,
    pub display_name: String,
    pub primary_rgba: [f32; 4],
    pub accent_rgba: [f32; 4],
    pub tail_badge_text: String,
    pub placard_limitations: Vec<String>,
}

pub fn liveries_for_aircraft(spec: &AircraftSpec) -> Vec<AircraftLivery> {
    match spec.id.as_str() {
        "wd172_skycrest" => vec![
            livery(
                "skycrest_trainer_blue",
                &spec.id,
                "N172WD",
                "Windward Flight Academy Blue",
                [0.95, 0.96, 0.98, 1.0],
                [0.10, 0.34, 0.72, 1.0],
                "WFA",
                spec,
            ),
            livery(
                "skycrest_crimson_stripe",
                &spec.id,
                "N472WA",
                "Pacific Heritage Red",
                [0.96, 0.94, 0.90, 1.0],
                [0.74, 0.14, 0.16, 1.0],
                "PAC",
                spec,
            ),
        ],
        "wd208_caravaner" => vec![
            livery(
                "caravaner_bush_orange",
                &spec.id,
                "N208AK",
                "Inside Passage Bush Orange",
                [0.96, 0.95, 0.92, 1.0],
                [0.88, 0.36, 0.08, 1.0],
                "AK-208",
                spec,
            ),
            livery(
                "caravaner_emerald_cargo",
                &spec.id,
                "N209FE",
                "Cascade Freight Emerald",
                [0.92, 0.94, 0.92, 1.0],
                [0.12, 0.44, 0.26, 1.0],
                "CAS",
                spec,
            ),
        ],
        "wd24_albatross" => vec![
            livery(
                "albatross_competition_white",
                &spec.id,
                "N24GL",
                "Soaring Competition White",
                [0.99, 0.99, 1.00, 1.0],
                [0.96, 0.42, 0.08, 1.0],
                "GL24",
                spec,
            ),
        ],
        "wd750_meridian" => vec![
            livery(
                "meridian_silver_navy",
                &spec.id,
                "N750MR",
                "Regional AirLink Silver/Navy",
                [0.93, 0.94, 0.96, 1.0],
                [0.08, 0.20, 0.46, 1.0],
                "RAL",
                spec,
            ),
        ],
        "wd22_sparrowhawk" => vec![
            livery(
                "sparrowhawk_sunburst",
                &spec.id,
                "N22RH",
                "Sonoran Heli Training Yellow",
                [0.96, 0.78, 0.12, 1.0],
                [0.15, 0.18, 0.22, 1.0],
                "HT22",
                spec,
            ),
        ],
        _ => vec![livery(
            "alpine_sar_crimson",
            &spec.id,
            "N412SR",
            "Alpine Search & Rescue",
            [0.86, 0.16, 0.14, 1.0],
            [0.96, 0.96, 0.96, 1.0],
            "SAR-412",
            spec,
        )],
    }
}

#[allow(clippy::too_many_arguments)]
fn livery(
    livery_id: &str,
    aircraft_id: &str,
    registration: &str,
    display_name: &str,
    primary_rgba: [f32; 4],
    accent_rgba: [f32; 4],
    tail_badge_text: &str,
    spec: &AircraftSpec,
) -> AircraftLivery {
    AircraftLivery {
        livery_id: livery_id.into(),
        aircraft_id: aircraft_id.into(),
        registration: registration.into(),
        display_name: display_name.into(),
        primary_rgba,
        accent_rgba,
        tail_badge_text: tail_badge_text.into(),
        placard_limitations: vec![
            format!("VNE {:.0} KIAS | VNO {:.0} KIAS", spec.limits.vne_kt, spec.limits.vno_kt),
            format!("G LIMITS +{:.1} / {:.1} G", spec.limits.max_g_pos, spec.limits.max_g_neg),
            format!("MTOW {:.0} KG | REG {}", spec.mass.max_takeoff_mass_kg, registration),
        ],
    }
}
