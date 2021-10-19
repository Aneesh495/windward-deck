//! Coastal tide offset, sea-state Beaufort wave swell model, offshore barge helipad,
//! and maritime coastal lighthouse locator.

use crate::airports::RegionId;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MarineEnvironmentState {
    pub beaufort_scale: u8,
    pub tide_offset_m: f64,
    pub significant_wave_height_m: f64,
    pub wave_period_s: f64,
    pub barge_helipad_ned: Option<[f64; 3]>,
}

impl MarineEnvironmentState {
    pub fn for_region(region: RegionId, wind_speed_kt: f64, local_hour: f64) -> Self {
        let beaufort = match wind_speed_kt {
            w if w < 4.0 => 1,
            w if w < 11.0 => 3,
            w if w < 22.0 => 5,
            w if w < 34.0 => 7,
            _ => 9,
        };
        // Semi-diurnal lunar tide oscillation (~12.42 hr period, +-1.4 m amplitude in Pacific/Alaska/Atlantic coasts)
        let tide_amp = match region {
            RegionId::AlaskaFjord => 2.8,
            RegionId::PacificNorthwest | RegionId::NewEnglandIsland | RegionId::SanFranciscoBay => 1.3,
            _ => 0.0,
        };
        let tide = tide_amp * ((local_hour / 12.42) * std::f64::consts::TAU).sin();
        let wave_h = if tide_amp > 0.0 {
            0.15 + (beaufort as f64).powf(1.4) * 0.14
        } else {
            0.0
        };
        let barge = match region {
            RegionId::PacificNorthwest | RegionId::AlaskaFjord | RegionId::NewEnglandIsland => {
                Some([-2200.0, 1800.0, -(3.8 + tide)])
            }
            _ => None,
        };

        Self {
            beaufort_scale: beaufort,
            tide_offset_m: tide,
            significant_wave_height_m: wave_h,
            wave_period_s: 5.5 + beaufort as f64 * 0.45,
            barge_helipad_ned: barge,
        }
    }

    pub fn wave_elevation_at(&self, north_m: f64, east_m: f64, sim_time_s: f64) -> f64 {
        if self.significant_wave_height_m <= 0.01 {
            return self.tide_offset_m;
        }
        let w = std::f64::consts::TAU / self.wave_period_s.max(2.0);
        let k1 = north_m * 0.045 + east_m * 0.025;
        let k2 = north_m * -0.022 + east_m * 0.052;
        self.tide_offset_m
            + self.significant_wave_height_m
                * 0.5
                * (0.65 * (k1 - w * sim_time_s).sin() + 0.35 * (k2 - w * 1.3 * sim_time_s).cos())
    }
}
