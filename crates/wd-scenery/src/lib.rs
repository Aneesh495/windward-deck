//! Scenery coordinate transforms, FAA NASR airports, multiresolution terrain streaming,
//! offline vector/elevation maps, weather presets, and time-of-day solar lighting.

pub mod airports;
pub mod chart;
pub mod corridor;
pub mod metar;
pub mod ocean_and_tides;
pub mod offline_map;
pub mod props;
pub mod streaming;
pub mod taxi_network;
pub mod terrain;
pub mod weather;

pub use airports::{
    all_airports, get_airport_by_icao, AirportSpec, HelipadSpec, PapiIndication, ParkingStandSpec,
    RegionId, RunwayEnd, RunwaySpec, SurfaceKind,
};
pub use chart::{
    render_sectional_chart_rgba, ChartRenderOptions, ChartWaypointOverlay, SectionalChartOutput,
};
pub use corridor::{
    AirspaceClass, AirspaceVolume, CorridorWorld, HardwareProfileTier, HardwareSpecRecommendation,
};
pub use metar::MetarReport;
pub use ocean_and_tides::MarineEnvironmentState;
pub use offline_map::{render_offline_map_rgba, OfflineMapData, OfflineMapStyle};
pub use props::{windsock_tip_offset_yup, PropKind, SceneryProp, WindsockPose};
pub use streaming::{
    StreamingBudget, StreamingTelemetry, TerrainStreamer, TerrainTile, TileKey, TileMeshVertex,
};
pub use taxi_network::{TaxiEdge, TaxiNetwork, TaxiNode};
pub use terrain::{
    BiomeKind, OsmBuildingBlock, OsmRoadSegment, SceneryProvenance, SceneryWorld,
};
pub use weather::{SkyLightingState, TimeOfDayPreset, WeatherCondition, WeatherPreset};

use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum SceneryError {
    #[error("unknown airport ICAO '{0}'")]
    UnknownAirport(String),
    #[error("invalid scenery configuration: {0}")]
    InvalidConfig(String),
    #[error("terrain math error: {0}")]
    Math(#[from] wd_math::MathError),
}
