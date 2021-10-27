//! Interactive desktop flight simulator UI, HOTAS input polling, and shared SimulatorSession.

pub mod desktop;
pub mod hud;
pub mod mfd_and_logbook_ui;
pub mod panels;
pub mod panels_and_hud_ext;
pub mod session;

pub use desktop::{launch_desktop_app, DesktopLaunchConfig};
pub use session::{FramePacingMetrics, SessionMode, SimulatorSession};
