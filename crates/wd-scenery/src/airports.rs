//! Six FAA NASR-compatible regional airports and three supplemental strips with surface semantics.

use crate::SceneryError;
use serde::{Deserialize, Serialize};
use wd_math::{DVec3, GeoPoint, LocalTangentFrame, DEG_TO_RAD, FT_TO_M};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RegionId {
    PacificNorthwest,
    SanFranciscoBay,
    RockyMountainAlpine,
    NewEnglandIsland,
    SouthwestMesa,
    AlaskaFjord,
}

impl RegionId {
    pub fn display_name(self) -> &'static str {
        match self {
            Self::PacificNorthwest => "Pacific Northwest Coast & Cascades",
            Self::SanFranciscoBay => "San Francisco Bay & Coastal Hills",
            Self::RockyMountainAlpine => "Rocky Mountain High-Altitude Valley",
            Self::NewEnglandIsland => "New England Island & Harbor",
            Self::SouthwestMesa => "Southwest Red-Rock Mesa & Canyons",
            Self::AlaskaFjord => "North Pacific Fjord & Glacial Channel",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceKind {
    Asphalt,
    Concrete,
    Turf,
    Gravel,
}

impl SurfaceKind {
    pub fn friction_scale(self) -> f64 {
        match self {
            Self::Asphalt => 1.0,
            Self::Concrete => 0.96,
            Self::Turf => 2.15,
            Self::Gravel => 1.75,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PapiIndication {
    TooHighFourWhite,
    SlightlyHighThreeWhiteOneRed,
    OnGlideTwoWhiteTwoRed,
    SlightlyLowOneWhiteThreeRed,
    TooLowFourRed,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunwayEnd {
    pub designator: String,
    pub threshold_north_m: f64,
    pub threshold_east_m: f64,
    pub heading_true_deg: f64,
    pub papi_glideslope_deg: f64,
    pub has_approach_lights: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunwaySpec {
    pub id: String,
    pub length_m: f64,
    pub width_m: f64,
    pub surface: SurfaceKind,
    pub elevation_m: f64,
    pub end_a: RunwayEnd,
    pub end_b: RunwayEnd,
}

impl RunwaySpec {
    /// Projects `(north, east)` onto `end_a` runway centerline frame:
    /// returns `(along_from_a_m, cross_right_m)`.
    pub fn project_onto_runway(&self, north_m: f64, east_m: f64) -> (f64, f64) {
        let hdg = self.end_a.heading_true_deg * DEG_TO_RAD;
        let dir_n = hdg.cos();
        let dir_e = hdg.sin();
        let right_n = -dir_e;
        let right_e = dir_n;
        let dn = north_m - self.end_a.threshold_north_m;
        let de = east_m - self.end_a.threshold_east_m;
        let along = dn * dir_n + de * dir_e;
        let cross = dn * right_n + de * right_e;
        (along, cross)
    }

    pub fn contains_point(&self, north_m: f64, east_m: f64, margin_m: f64) -> bool {
        let (along, cross) = self.project_onto_runway(north_m, east_m);
        along >= -margin_m
            && along <= self.length_m + margin_m
            && cross.abs() <= 0.5 * self.width_m + margin_m
    }

    /// Evaluates 4-light PAPI visual glideslope indication approaching `end_a` (threshold at `along = 0`).
    pub fn evaluate_papi(&self, pos_ned_m: DVec3) -> PapiIndication {
        let (along, _) = self.project_onto_runway(pos_ned_m.x, pos_ned_m.y);
        // PAPI sits ~300 m past threshold
        let dist_to_papi = (300.0 - along).max(30.0);
        let height_above_rwy = (-pos_ned_m.z - self.elevation_m).max(0.0);
        let angle_deg = (height_above_rwy / dist_to_papi).atan().to_degrees();
        let gs = self.end_a.papi_glideslope_deg;
        if angle_deg > gs + 0.55 {
            PapiIndication::TooHighFourWhite
        } else if angle_deg > gs + 0.20 {
            PapiIndication::SlightlyHighThreeWhiteOneRed
        } else if angle_deg >= gs - 0.20 {
            PapiIndication::OnGlideTwoWhiteTwoRed
        } else if angle_deg >= gs - 0.55 {
            PapiIndication::SlightlyLowOneWhiteThreeRed
        } else {
            PapiIndication::TooLowFourRed
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParkingStandSpec {
    pub id: String,
    pub north_m: f64,
    pub east_m: f64,
    pub heading_true_deg: f64,
    pub elevation_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HelipadSpec {
    pub id: String,
    pub north_m: f64,
    pub east_m: f64,
    pub radius_m: f64,
    pub elevation_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AirportSpec {
    pub icao: String,
    pub name: String,
    pub city: String,
    pub region: RegionId,
    pub is_fictional_supplemental: bool,
    pub datum: GeoPoint,
    pub elevation_m: f64,
    pub tower_ned_m: DVec3,
    pub runways: Vec<RunwaySpec>,
    pub parking_stands: Vec<ParkingStandSpec>,
    pub helipads: Vec<HelipadSpec>,
    pub data_provenance: String,
}

impl AirportSpec {
    pub fn tangent_frame(&self) -> LocalTangentFrame {
        LocalTangentFrame::new(self.datum)
    }

    pub fn primary_runway(&self) -> &RunwaySpec {
        &self.runways[0]
    }
}

fn make_runway(
    id: &str,
    center_n: f64,
    center_e: f64,
    heading_a_deg: f64,
    length_m: f64,
    width_m: f64,
    elevation_m: f64,
    surface: SurfaceKind,
    des_a: &str,
    des_b: &str,
    has_als: bool,
) -> RunwaySpec {
    let hdg_rad = heading_a_deg * DEG_TO_RAD;
    let half = 0.5 * length_m;
    let dn = hdg_rad.cos() * half;
    let de = hdg_rad.sin() * half;
    RunwaySpec {
        id: id.into(),
        length_m,
        width_m,
        surface,
        elevation_m,
        end_a: RunwayEnd {
            designator: des_a.into(),
            threshold_north_m: center_n - dn,
            threshold_east_m: center_e - de,
            heading_true_deg: heading_a_deg,
            papi_glideslope_deg: 3.0,
            has_approach_lights: has_als,
        },
        end_b: RunwayEnd {
            designator: des_b.into(),
            threshold_north_m: center_n + dn,
            threshold_east_m: center_e + de,
            heading_true_deg: (heading_a_deg + 180.0).rem_euclid(360.0),
            papi_glideslope_deg: 3.0,
            has_approach_lights: has_als,
        },
    }
}

pub fn all_airports() -> Vec<AirportSpec> {
    vec![
        // 1. KPAE - Paine Field, Everett WA (Pacific Northwest)
        AirportSpec {
            icao: "KPAE".into(),
            name: "Snohomish County / Paine Field".into(),
            city: "Everett, WA".into(),
            region: RegionId::PacificNorthwest,
            is_fictional_supplemental: false,
            datum: GeoPoint::new(47.9063, -122.2816, 606.0 * FT_TO_M).unwrap(),
            elevation_m: 606.0 * FT_TO_M,
            tower_ned_m: DVec3::new(140.0, 210.0, -(606.0 * FT_TO_M + 38.0)),
            runways: vec![
                make_runway(
                    "16R/34L",
                    0.0,
                    0.0,
                    163.0,
                    2746.0,
                    46.0,
                    606.0 * FT_TO_M,
                    SurfaceKind::Asphalt,
                    "16R",
                    "34L",
                    true,
                ),
                make_runway(
                    "16L/34R",
                    120.0,
                    240.0,
                    163.0,
                    914.0,
                    23.0,
                    606.0 * FT_TO_M,
                    SurfaceKind::Asphalt,
                    "16L",
                    "34R",
                    false,
                ),
            ],
            parking_stands: vec![
                ParkingStandSpec {
                    id: "GA-Stand-1".into(),
                    north_m: 380.0,
                    east_m: 145.0,
                    heading_true_deg: 253.0,
                    elevation_m: 606.0 * FT_TO_M,
                },
                ParkingStandSpec {
                    id: "Ramp-North".into(),
                    north_m: 620.0,
                    east_m: -135.0,
                    heading_true_deg: 163.0,
                    elevation_m: 606.0 * FT_TO_M,
                },
            ],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 260.0,
                east_m: 155.0,
                radius_m: 16.0,
                elevation_m: 606.0 * FT_TO_M,
            }],
            data_provenance: "FAA NASR Public Domain Airport Datum (KPAE) + Windward Deck synthetic apron/OSM city layout".into(),
        },
        // 2. WN42 - Fictional Cascade Meadow Strip (Pacific Northwest supplemental)
        AirportSpec {
            icao: "WN42".into(),
            name: "Cascade Meadow Backcountry Strip".into(),
            city: "Sultan Foothills, WA".into(),
            region: RegionId::PacificNorthwest,
            is_fictional_supplemental: true,
            datum: GeoPoint::new(47.8710, -121.8050, 420.0).unwrap(),
            elevation_m: 420.0,
            tower_ned_m: DVec3::new(40.0, 75.0, -432.0),
            runways: vec![make_runway(
                "09/27",
                0.0,
                0.0,
                92.0,
                780.0,
                24.0,
                420.0,
                SurfaceKind::Turf,
                "09",
                "27",
                false,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Turf-TieDown-1".into(),
                north_m: 55.0,
                east_m: -180.0,
                heading_true_deg: 92.0,
                elevation_m: 420.0,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 60.0,
                east_m: 80.0,
                radius_m: 14.0,
                elevation_m: 420.0,
            }],
            data_provenance: "Windward Deck Original Fictional Supplemental Strip (MIT)".into(),
        },
        // 3. KSQL - San Carlos, CA (San Francisco Bay)
        AirportSpec {
            icao: "KSQL".into(),
            name: "San Carlos Airport".into(),
            city: "San Carlos, CA".into(),
            region: RegionId::SanFranciscoBay,
            is_fictional_supplemental: false,
            datum: GeoPoint::new(37.5119, -122.2495, 6.0 * FT_TO_M).unwrap(),
            elevation_m: 6.0 * FT_TO_M,
            tower_ned_m: DVec3::new(90.0, -125.0, -(6.0 * FT_TO_M + 26.0)),
            runways: vec![make_runway(
                "12/30",
                0.0,
                0.0,
                134.0,
                799.0,
                23.0,
                6.0 * FT_TO_M,
                SurfaceKind::Asphalt,
                "12",
                "30",
                true,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Bay-Transient-1".into(),
                north_m: 120.0,
                east_m: -115.0,
                heading_true_deg: 134.0,
                elevation_m: 6.0 * FT_TO_M,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: -80.0,
                east_m: -95.0,
                radius_m: 14.0,
                elevation_m: 6.0 * FT_TO_M,
            }],
            data_provenance: "FAA NASR Public Domain Airport Datum (KSQL) + Windward Deck Bayshore terrain".into(),
        },
        // 4. KASE - Aspen-Pitkin County, CO (Rocky Mountain Alpine)
        AirportSpec {
            icao: "KASE".into(),
            name: "Aspen-Pitkin County / Sardy Field".into(),
            city: "Aspen, CO".into(),
            region: RegionId::RockyMountainAlpine,
            is_fictional_supplemental: false,
            datum: GeoPoint::new(39.2232, -106.8689, 7820.0 * FT_TO_M).unwrap(),
            elevation_m: 7820.0 * FT_TO_M,
            tower_ned_m: DVec3::new(110.0, 180.0, -(7820.0 * FT_TO_M + 32.0)),
            runways: vec![make_runway(
                "15/33",
                0.0,
                0.0,
                156.0,
                2440.0,
                30.0,
                7820.0 * FT_TO_M,
                SurfaceKind::Asphalt,
                "15",
                "33",
                true,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Alpine-Ramp-1".into(),
                north_m: 410.0,
                east_m: 120.0,
                heading_true_deg: 246.0,
                elevation_m: 7820.0 * FT_TO_M,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 310.0,
                east_m: 140.0,
                radius_m: 16.0,
                elevation_m: 7820.0 * FT_TO_M,
            }],
            data_provenance: "FAA NASR Public Domain Airport Datum (KASE) + Windward Deck alpine valley relief".into(),
        },
        // 5. CO88 - Fictional Timberline Helipad (Rocky Mountain supplemental)
        AirportSpec {
            icao: "CO88".into(),
            name: "Timberline Ridge Rescue Pad".into(),
            city: "Independence Pass, CO".into(),
            region: RegionId::RockyMountainAlpine,
            is_fictional_supplemental: true,
            datum: GeoPoint::new(39.1180, -106.6450, 2938.0).unwrap(),
            elevation_m: 2938.0,
            tower_ned_m: DVec3::new(25.0, 45.0, -2946.0),
            runways: vec![make_runway(
                "14/32",
                0.0,
                0.0,
                140.0,
                520.0,
                18.0,
                2938.0,
                SurfaceKind::Gravel,
                "14",
                "32",
                false,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Rescue-Pad-West".into(),
                north_m: 45.0,
                east_m: -65.0,
                heading_true_deg: 140.0,
                elevation_m: 2938.0,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 0.0,
                east_m: 55.0,
                radius_m: 15.0,
                elevation_m: 2938.0,
            }],
            data_provenance: "Windward Deck Original Fictional Mountain Rescue Pad (MIT)".into(),
        },
        // 6. KACK - Nantucket Memorial, MA (New England Island)
        AirportSpec {
            icao: "KACK".into(),
            name: "Nantucket Memorial Airport".into(),
            city: "Nantucket, MA".into(),
            region: RegionId::NewEnglandIsland,
            is_fictional_supplemental: false,
            datum: GeoPoint::new(41.2531, -70.0602, 48.0 * FT_TO_M).unwrap(),
            elevation_m: 48.0 * FT_TO_M,
            tower_ned_m: DVec3::new(190.0, -140.0, -(48.0 * FT_TO_M + 29.0)),
            runways: vec![
                make_runway(
                    "06/24",
                    0.0,
                    0.0,
                    44.0,
                    1921.0,
                    46.0,
                    48.0 * FT_TO_M,
                    SurfaceKind::Asphalt,
                    "06",
                    "24",
                    true,
                ),
                make_runway(
                    "15/33",
                    140.0,
                    -180.0,
                    134.0,
                    1372.0,
                    30.0,
                    48.0 * FT_TO_M,
                    SurfaceKind::Asphalt,
                    "15",
                    "33",
                    false,
                ),
            ],
            parking_stands: vec![ParkingStandSpec {
                id: "Island-Apron-1".into(),
                north_m: 240.0,
                east_m: -160.0,
                heading_true_deg: 134.0,
                elevation_m: 48.0 * FT_TO_M,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 290.0,
                east_m: -110.0,
                radius_m: 15.0,
                elevation_m: 48.0 * FT_TO_M,
            }],
            data_provenance: "FAA NASR Public Domain Airport Datum (KACK) + Windward Deck coastal island mesh".into(),
        },
        // 7. KSEZ - Sedona, AZ (Southwest Mesa)
        AirportSpec {
            icao: "KSEZ".into(),
            name: "Sedona Mesa Airport".into(),
            city: "Sedona, AZ".into(),
            region: RegionId::SouthwestMesa,
            is_fictional_supplemental: false,
            datum: GeoPoint::new(34.8486, -111.7885, 4830.0 * FT_TO_M).unwrap(),
            elevation_m: 4830.0 * FT_TO_M,
            tower_ned_m: DVec3::new(-90.0, 120.0, -(4830.0 * FT_TO_M + 22.0)),
            runways: vec![make_runway(
                "03/21",
                0.0,
                0.0,
                42.0,
                1564.0,
                30.0,
                4830.0 * FT_TO_M,
                SurfaceKind::Asphalt,
                "03",
                "21",
                true,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Mesa-Ramp-1".into(),
                north_m: -160.0,
                east_m: 115.0,
                heading_true_deg: 312.0,
                elevation_m: 4830.0 * FT_TO_M,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: -240.0,
                east_m: 110.0,
                radius_m: 15.0,
                elevation_m: 4830.0 * FT_TO_M,
            }],
            data_provenance: "FAA NASR Public Domain Airport Datum (KSEZ) + Windward Deck red-rock canyon synthesis".into(),
        },
        // 8. PAJN - Juneau, AK (Alaska Fjord)
        AirportSpec {
            icao: "PAJN".into(),
            name: "Juneau International Airport".into(),
            city: "Juneau, AK".into(),
            region: RegionId::AlaskaFjord,
            is_fictional_supplemental: false,
            datum: GeoPoint::new(58.3550, -134.5763, 21.0 * FT_TO_M).unwrap(),
            elevation_m: 21.0 * FT_TO_M,
            tower_ned_m: DVec3::new(150.0, 160.0, -(21.0 * FT_TO_M + 34.0)),
            runways: vec![make_runway(
                "08/26",
                0.0,
                0.0,
                96.0,
                2699.0,
                46.0,
                21.0 * FT_TO_M,
                SurfaceKind::Asphalt,
                "08",
                "26",
                true,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Fjord-Ramp-1".into(),
                north_m: 185.0,
                east_m: -260.0,
                heading_true_deg: 186.0,
                elevation_m: 21.0 * FT_TO_M,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 185.0,
                east_m: 220.0,
                radius_m: 17.0,
                elevation_m: 21.0 * FT_TO_M,
            }],
            data_provenance: "FAA NASR Public Domain Airport Datum (PAJN) + Windward Deck glacial channel mesh".into(),
        },
        // 9. AK91 - Fictional Glacier Pad (Alaska Fjord supplemental)
        AirportSpec {
            icao: "AK91".into(),
            name: "Mendenhall Glacier Forward Pad".into(),
            city: "Juneau Icefield, AK".into(),
            region: RegionId::AlaskaFjord,
            is_fictional_supplemental: true,
            datum: GeoPoint::new(58.4320, -134.4820, 310.0).unwrap(),
            elevation_m: 310.0,
            tower_ned_m: DVec3::new(25.0, 35.0, -318.0),
            runways: vec![make_runway(
                "07/25",
                0.0,
                0.0,
                75.0,
                480.0,
                20.0,
                310.0,
                SurfaceKind::Gravel,
                "07",
                "25",
                false,
            )],
            parking_stands: vec![ParkingStandSpec {
                id: "Icefield-Stand-1".into(),
                north_m: 45.0,
                east_m: -50.0,
                heading_true_deg: 75.0,
                elevation_m: 310.0,
            }],
            helipads: vec![HelipadSpec {
                id: "H1".into(),
                north_m: 0.0,
                east_m: 50.0,
                radius_m: 15.0,
                elevation_m: 310.0,
            }],
            data_provenance: "Windward Deck Original Fictional Glacial Pad (MIT)".into(),
        },
    ]
}

pub fn get_airport_by_icao(icao: &str) -> Result<AirportSpec, SceneryError> {
    let key = icao.trim().to_ascii_uppercase();
    all_airports()
        .into_iter()
        .find(|a| a.icao == key)
        .ok_or(SceneryError::UnknownAirport(key))
}
