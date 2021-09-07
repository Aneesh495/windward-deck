//! Spatial 3D meteorology, winds aloft, orographic soaring, icing hazards, and AIRMET/SIGMET bulletins.

pub mod met_grid;
pub mod precipitation;
pub mod sigmet;
pub mod soaring;

pub use met_grid::{SpatialWeatherField, WindAloftLayer};
pub use precipitation::{
    compute_runway_visual_range_m, evaluate_icing_hazard, IcingAssessment, IcingSeverity,
};
pub use sigmet::{
    brief_route_weather, generate_bulletins_for_region, HazardBulletinKind, RouteWeatherBriefing,
    WeatherHazardBulletin,
};
pub use soaring::{sample_soaring_vertical_velocity, SoaringLiftSample};
