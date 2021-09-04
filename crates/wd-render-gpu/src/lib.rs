//! Hardware 3D GPU renderer using wgpu (Metal on macOS, Vulkan/GL on Linux/Windows).

pub mod cockpit_3d;
pub mod renderer;
pub mod scene;
pub mod world_lighting;

pub use renderer::{GpuAdapterMetadata, GpuFrameOutput, GpuRenderError, GpuRenderer};
pub use scene::{build_scene_buffers, build_scene_buffers_with_wind, GpuSceneData, GpuVertex};
