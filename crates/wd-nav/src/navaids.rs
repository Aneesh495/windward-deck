//! Regional VOR, VORTAC, ILS, NDB, and Airport COM frequency catalog across all 6 regions.

use serde::{Deserialize, Serialize};
use wd_math::GeoPoint;
use wd_scenery::{get_airport_by_icao, RegionId};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NavaidKind {
    VorDme,
    Vortac,
    IlsLocalizer,
    Ndb,
    TerminalFix,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavaidSpec {
    pub ident: String,
    pub name: String,
    pub kind: NavaidKind,
    pub region: RegionId,
    pub freq_mhz: f64,
    pub position: GeoPoint,
    pub magnetic_variation_deg: f64,
    pub range_nm: f64,
    /// Course heading for ILS localizers (`None` for omnidirectional VOR/NDB).
    pub front_course_mag_deg: Option<f64>,
    /// Glideslope angle in degrees if ILS.
    pub glideslope_deg: Option<f64>,
    pub morse_code: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadioFrequencySet {
    pub icao: String,
    pub atis_mhz: f64,
    pub tower_mhz: f64,
    pub ground_mhz: f64,
    pub approach_mhz: f64,
}

pub fn radio_frequencies_for_airport(icao: &str) -> RadioFrequencySet {
    match icao {
        "KPAE" => RadioFrequencySet {
            icao: "KPAE".into(),
            atis_mhz: 128.65,
            tower_mhz: 120.20,
            ground_mhz: 121.80,
            approach_mhz: 120.10,
        },
        "KSQL" => RadioFrequencySet {
            icao: "KSQL".into(),
            atis_mhz: 125.90,
            tower_mhz: 119.00,
            ground_mhz: 121.60,
            approach_mhz: 135.65,
        },
        "KASE" => RadioFrequencySet {
            icao: "KASE".into(),
            atis_mhz: 120.40,
            tower_mhz: 118.85,
            ground_mhz: 121.90,
            approach_mhz: 123.80,
        },
        "KACK" => RadioFrequencySet {
            icao: "KACK".into(),
            atis_mhz: 127.50,
            tower_mhz: 118.30,
            ground_mhz: 121.70,
            approach_mhz: 126.10,
        },
        "KSEZ" => RadioFrequencySet {
            icao: "KSEZ".into(),
            atis_mhz: 118.52,
            tower_mhz: 122.80,
            ground_mhz: 122.80,
            approach_mhz: 128.15,
        },
        "PAJN" => RadioFrequencySet {
            icao: "PAJN".into(),
            atis_mhz: 135.20,
            tower_mhz: 118.70,
            ground_mhz: 121.90,
            approach_mhz: 125.00,
        },
        other => RadioFrequencySet {
            icao: other.into(),
            atis_mhz: 122.75,
            tower_mhz: 122.90,
            ground_mhz: 122.90,
            approach_mhz: 124.50,
        },
    }
}

pub fn all_navaids() -> Vec<NavaidSpec> {
    let kpae = get_airport_by_icao("KPAE").unwrap();
    let ksql = get_airport_by_icao("KSQL").unwrap();
    let kase = get_airport_by_icao("KASE").unwrap();
    let kack = get_airport_by_icao("KACK").unwrap();
    let ksez = get_airport_by_icao("KSEZ").unwrap();
    let pajn = get_airport_by_icao("PAJN").unwrap();

    vec![
        // Pacific Northwest
        NavaidSpec {
            ident: "PAE".into(),
            name: "Paine VOR/DME".into(),
            kind: NavaidKind::VorDme,
            region: RegionId::PacificNorthwest,
            freq_mhz: 110.60,
            position: kpae.datum,
            magnetic_variation_deg: 15.4,
            range_nm: 60.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: ".--. .- .".into(),
        },
        NavaidSpec {
            ident: "IPAE".into(),
            name: "Paine ILS RWY 16R".into(),
            kind: NavaidKind::IlsLocalizer,
            region: RegionId::PacificNorthwest,
            freq_mhz: 109.30,
            position: kpae.datum,
            magnetic_variation_deg: 15.4,
            range_nm: 25.0,
            front_course_mag_deg: Some(148.0),
            glideslope_deg: Some(3.0),
            morse_code: ".. .--. .- .".into(),
        },
        NavaidSpec {
            ident: "SEA".into(),
            name: "Seattle VORTAC".into(),
            kind: NavaidKind::Vortac,
            region: RegionId::PacificNorthwest,
            freq_mhz: 116.80,
            position: GeoPoint::new(47.4354, -122.3096, 108.0).unwrap(),
            magnetic_variation_deg: 15.2,
            range_nm: 130.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: "... . .-".into(),
        },
        // San Francisco Bay
        NavaidSpec {
            ident: "SFO".into(),
            name: "San Francisco VOR/DME".into(),
            kind: NavaidKind::VorDme,
            region: RegionId::SanFranciscoBay,
            freq_mhz: 115.80,
            position: GeoPoint::new(37.6195, -122.3739, 4.0).unwrap(),
            magnetic_variation_deg: 13.1,
            range_nm: 80.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: "... ..-. ---".into(),
        },
        NavaidSpec {
            ident: "ISQL".into(),
            name: "San Carlos LOC RWY 12".into(),
            kind: NavaidKind::IlsLocalizer,
            region: RegionId::SanFranciscoBay,
            freq_mhz: 111.10,
            position: ksql.datum,
            magnetic_variation_deg: 13.1,
            range_nm: 20.0,
            front_course_mag_deg: Some(121.0),
            glideslope_deg: Some(3.0),
            morse_code: ".. ... --.- .-..".into(),
        },
        // Rocky Mountain Alpine
        NavaidSpec {
            ident: "DBL".into(),
            name: "Red Table VOR/DME".into(),
            kind: NavaidKind::VorDme,
            region: RegionId::RockyMountainAlpine,
            freq_mhz: 113.00,
            position: GeoPoint::new(39.4393, -106.8947, 3600.0).unwrap(),
            magnetic_variation_deg: 8.4,
            range_nm: 100.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: "-.. -... .-..".into(),
        },
        NavaidSpec {
            ident: "IASE".into(),
            name: "Aspen LOC/DME RWY 15".into(),
            kind: NavaidKind::IlsLocalizer,
            region: RegionId::RockyMountainAlpine,
            freq_mhz: 111.15,
            position: kase.datum,
            magnetic_variation_deg: 8.4,
            range_nm: 24.0,
            front_course_mag_deg: Some(148.0),
            glideslope_deg: Some(3.5),
            morse_code: ".. .- ... .".into(),
        },
        // New England Island
        NavaidSpec {
            ident: "ACK".into(),
            name: "Nantucket VOR/DME".into(),
            kind: NavaidKind::VorDme,
            region: RegionId::NewEnglandIsland,
            freq_mhz: 116.20,
            position: kack.datum,
            magnetic_variation_deg: -14.8,
            range_nm: 90.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: ".- -.-. -.-".into(),
        },
        NavaidSpec {
            ident: "IACK".into(),
            name: "Nantucket ILS RWY 06".into(),
            kind: NavaidKind::IlsLocalizer,
            region: RegionId::NewEnglandIsland,
            freq_mhz: 109.10,
            position: kack.datum,
            magnetic_variation_deg: -14.8,
            range_nm: 24.0,
            front_course_mag_deg: Some(59.0),
            glideslope_deg: Some(3.0),
            morse_code: ".. .- -.-. -.-".into(),
        },
        // Southwest Mesa
        NavaidSpec {
            ident: "FLG".into(),
            name: "Flagstaff VOR/DME".into(),
            kind: NavaidKind::VorDme,
            region: RegionId::SouthwestMesa,
            freq_mhz: 113.85,
            position: GeoPoint::new(35.1472, -111.6742, 2135.0).unwrap(),
            magnetic_variation_deg: 9.8,
            range_nm: 90.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: "..-. .-.. --.".into(),
        },
        NavaidSpec {
            ident: "ISEZ".into(),
            name: "Sedona Localizer RWY 03".into(),
            kind: NavaidKind::IlsLocalizer,
            region: RegionId::SouthwestMesa,
            freq_mhz: 110.30,
            position: ksez.datum,
            magnetic_variation_deg: 9.8,
            range_nm: 22.0,
            front_course_mag_deg: Some(32.0),
            glideslope_deg: Some(3.0),
            morse_code: ".. ... . --..".into(),
        },
        // Alaska Fjord
        NavaidSpec {
            ident: "JNU".into(),
            name: "Juneau LDA/DME RWY 08".into(),
            kind: NavaidKind::IlsLocalizer,
            region: RegionId::AlaskaFjord,
            freq_mhz: 109.90,
            position: pajn.datum,
            magnetic_variation_deg: 17.5,
            range_nm: 25.0,
            front_course_mag_deg: Some(79.0),
            glideslope_deg: Some(3.2),
            morse_code: ".--- -. ..-".into(),
        },
        NavaidSpec {
            ident: "SSR".into(),
            name: "Sisters Island VORTAC".into(),
            kind: NavaidKind::Vortac,
            region: RegionId::AlaskaFjord,
            freq_mhz: 114.00,
            position: GeoPoint::new(58.1776, -135.2588, 12.0).unwrap(),
            magnetic_variation_deg: 17.6,
            range_nm: 120.0,
            front_course_mag_deg: None,
            glideslope_deg: None,
            morse_code: "... ... .-.".into(),
        },
    ]
}

pub fn navaids_for_region(region: RegionId) -> Vec<NavaidSpec> {
    all_navaids()
        .into_iter()
        .filter(|n| n.region == region)
        .collect()
}
