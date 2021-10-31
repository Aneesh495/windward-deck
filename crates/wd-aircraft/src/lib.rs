//! Aircraft specifications, aerodynamic/rotor models, provenance, and glTF 2.0 3D meshes.

pub mod airframe_mesh;
pub mod catalog_systems_data;
pub mod cockpit_mesh;
pub mod fleet;
pub mod flight_manual;
pub mod gltf;
pub mod livery;
pub mod schema;
pub mod systems_specs;
pub mod weight_balance;

pub use airframe_mesh::{
    build_cambered_wing_panel, build_lofted_fuselage_tube, generate_airframe_detail_parts,
    naca_4digit_coords,
};
pub use catalog_systems_data::{
    build_aircraft_systems_dossier, AircraftPhaseChecklist, AircraftSystemsDossier,
    BreakerLoadSpec, RotorBladeStation,
};
pub use cockpit_mesh::{CockpitPanelSpec, GaugeMount, MeshSegment};
pub use fleet::{all_aircraft, get_aircraft_by_id, ShippedAircraftId};
pub use flight_manual::{
    CruisePowerRow, EmergencyProcedureCard, FlightManual, HeightVelocityZonePoint,
};
pub use gltf::{GltfAsset, GltfDocument, MeshPart, MeshPrimitive, SubPartRole, Vertex};
pub use livery::{liveries_for_aircraft, AircraftLivery};
pub use schema::{
    AeroTables, AircraftError, AircraftFamily, AircraftSpec, CockpitLimits, ConfigVersion,
    ElectricalSpec, EngineKind, FuelSpec, GearPointSpec, LandingGearSpec, MassInertiaSpec,
    PropulsionSpec, ProvenanceRecord, RotorSpec,
};
pub use systems_specs::{
    engine_thermal_limits_for, evaluate_engine_thermal_state, EngineHealthBand,
    EngineThermalLimits, EngineThermalReadout,
};
pub use weight_balance::{
    compute_performance_card, CgLimits, LoadingStation, PerformanceCard, WeightBalanceEvaluation,
    WeightBalanceManifest,
};
