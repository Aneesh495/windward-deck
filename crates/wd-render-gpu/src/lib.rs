//! Hardware 3D GPU renderer using wgpu (Metal on macOS, Vulkan/GL on Linux/Windows).

pub mod cockpit_3d;
pub mod instruments_3d_overlay;
pub mod renderer;
pub mod runway_markings_and_traffic;
pub mod scene;
pub mod terrain_details;
pub mod wet_weather_and_particles;
pub mod world_lighting;

pub use renderer::{GpuAdapterMetadata, GpuFrameOutput, GpuRenderError, GpuRenderer};
pub use runway_markings_and_traffic::{append_ai_traffic_aircraft, append_runway_markings_and_taxi_lines};
pub use scene::{build_scene_buffers, build_scene_buffers_with_wind, GpuSceneData, GpuVertex};
pub use wet_weather_and_particles::append_weather_and_wake_effects_3d;
