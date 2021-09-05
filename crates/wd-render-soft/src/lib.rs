//! Pure-CPU deterministic 3D software rendering reference for Windward Deck (G05).

pub mod cockpit_2d;
pub mod font;
pub mod raster;

pub use raster::{SoftFrameOutput, SoftRenderError, SoftwareRenderer};
