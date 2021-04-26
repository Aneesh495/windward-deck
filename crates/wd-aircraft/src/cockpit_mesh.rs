//! Cockpit interior geometry & panel cutout specifications per aircraft family.

use crate::schema::{AircraftFamily, AircraftSpec};
use serde::{Deserialize, Serialize};
use wd_math::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GaugeMount {
    Airspeed,
    Attitude,
    Altimeter,
    VerticalSpeed,
    HeadingHsi,
    TurnCoordinator,
    EngineRpmTorque,
    RotorRpm,
    FuelElectrical,
    PfdGlass,
    MfdMap,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshSegment {
    pub name: String,
    pub center: Vec3,
    pub half_extents: Vec3,
    pub color: [f32; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CockpitPanelSpec {
    pub aircraft_id: String,
    pub panel_style: String,
    pub gauges: Vec<GaugeMount>,
    pub glareshield_color: [f32; 4],
    pub panel_color: [f32; 4],
    pub structural_posts: Vec<MeshSegment>,
    pub control_stick_origin: Vec3,
}

impl CockpitPanelSpec {
    pub fn for_aircraft(spec: &AircraftSpec) -> Self {
        let gauges = match spec.family {
            AircraftFamily::Trainer => vec![
                GaugeMount::Airspeed,
                GaugeMount::Attitude,
                GaugeMount::Altimeter,
                GaugeMount::TurnCoordinator,
                GaugeMount::HeadingHsi,
                GaugeMount::VerticalSpeed,
                GaugeMount::EngineRpmTorque,
                GaugeMount::FuelElectrical,
                GaugeMount::MfdMap,
            ],
            AircraftFamily::Turboprop => vec![
                GaugeMount::PfdGlass,
                GaugeMount::MfdMap,
                GaugeMount::Airspeed,
                GaugeMount::Attitude,
                GaugeMount::Altimeter,
                GaugeMount::EngineRpmTorque,
                GaugeMount::FuelElectrical,
            ],
            AircraftFamily::Glider => vec![
                GaugeMount::Airspeed,
                GaugeMount::Altimeter,
                GaugeMount::VerticalSpeed,
                GaugeMount::HeadingHsi,
                GaugeMount::MfdMap,
            ],
            AircraftFamily::RegionalJet => vec![
                GaugeMount::PfdGlass,
                GaugeMount::MfdMap,
                GaugeMount::Attitude,
                GaugeMount::Altimeter,
                GaugeMount::EngineRpmTorque,
                GaugeMount::FuelElectrical,
            ],
            AircraftFamily::LightRotorcraft => vec![
                GaugeMount::Airspeed,
                GaugeMount::Attitude,
                GaugeMount::Altimeter,
                GaugeMount::VerticalSpeed,
                GaugeMount::HeadingHsi,
                GaugeMount::RotorRpm,
                GaugeMount::EngineRpmTorque,
                GaugeMount::FuelElectrical,
            ],
            AircraftFamily::UtilityRotorcraft => vec![
                GaugeMount::PfdGlass,
                GaugeMount::MfdMap,
                GaugeMount::RotorRpm,
                GaugeMount::EngineRpmTorque,
                GaugeMount::Attitude,
                GaugeMount::Altimeter,
                GaugeMount::VerticalSpeed,
                GaugeMount::FuelElectrical,
            ],
        };

        let posts = if spec.family.is_rotorcraft() {
            vec![
                MeshSegment {
                    name: "center_pedestal".into(),
                    center: Vec3::new(0.0, -0.32, -0.52),
                    half_extents: Vec3::new(0.14, 0.28, 0.16),
                    color: [0.14, 0.16, 0.19, 1.0],
                },
                MeshSegment {
                    name: "canopy_bow_left".into(),
                    center: Vec3::new(-0.56, 0.18, -0.45),
                    half_extents: Vec3::new(0.028, 0.42, 0.028),
                    color: [0.11, 0.12, 0.14, 1.0],
                },
                MeshSegment {
                    name: "canopy_bow_right".into(),
                    center: Vec3::new(0.56, 0.18, -0.45),
                    half_extents: Vec3::new(0.028, 0.42, 0.028),
                    color: [0.11, 0.12, 0.14, 1.0],
                },
            ]
        } else {
            vec![
                MeshSegment {
                    name: "glareshield".into(),
                    center: Vec3::new(0.0, -0.14, -0.56),
                    half_extents: Vec3::new(0.58, 0.04, 0.18),
                    color: [0.10, 0.11, 0.13, 1.0],
                },
                MeshSegment {
                    name: "windscreen_post_left".into(),
                    center: Vec3::new(-0.54, 0.16, -0.48),
                    half_extents: Vec3::new(0.025, 0.34, 0.025),
                    color: [0.14, 0.16, 0.18, 1.0],
                },
                MeshSegment {
                    name: "windscreen_post_right".into(),
                    center: Vec3::new(0.54, 0.16, -0.48),
                    half_extents: Vec3::new(0.025, 0.34, 0.025),
                    color: [0.14, 0.16, 0.18, 1.0],
                },
            ]
        };

        Self {
            aircraft_id: spec.id.clone(),
            panel_style: if matches!(
                spec.family,
                AircraftFamily::RegionalJet | AircraftFamily::Turboprop | AircraftFamily::UtilityRotorcraft
            ) {
                "glass_efis".into()
            } else {
                "steam_sixpack".into()
            },
            gauges,
            glareshield_color: [0.09, 0.10, 0.12, 1.0],
            panel_color: [0.18, 0.20, 0.24, 1.0],
            structural_posts: posts,
            control_stick_origin: Vec3::new(0.0, -0.42, -0.35),
        }
    }
}
