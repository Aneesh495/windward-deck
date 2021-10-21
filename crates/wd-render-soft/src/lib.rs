//! Pure-CPU deterministic 3D software rendering reference for Windward Deck (G05).

pub mod cockpit_2d;
pub mod font;
pub mod raster;
pub mod shaders_and_particles;
pub mod terrain_shaders;

pub use raster::{SoftFrameOutput, SoftRenderError, SoftwareRenderer};
pub use shaders_and_particles::{apply_soft_atmosphere_and_particles, SoftAtmosphereStats};
pub use terrain_shaders::shade_terrain_fragment_soft;
