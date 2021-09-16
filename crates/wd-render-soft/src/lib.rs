//! Pure-CPU deterministic 3D software rendering reference for Windward Deck (G05).

pub mod cockpit_2d;
pub mod font;
pub mod raster;
pub mod terrain_shaders;

pub use raster::{SoftFrameOutput, SoftRenderError, SoftwareRenderer};
pub use terrain_shaders::shade_terrain_fragment_soft;
