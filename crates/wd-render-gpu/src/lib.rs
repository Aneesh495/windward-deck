//! Hardware 3D GPU renderer using wgpu (Metal on macOS, Vulkan/GL on Linux/Windows).

pub mod renderer;
pub mod scene;

pub use renderer::{GpuAdapterMetadata, GpuFrameOutput, GpuRenderError, GpuRenderer};
pub use scene::{build_scene_buffers, GpuSceneData, GpuVertex};
