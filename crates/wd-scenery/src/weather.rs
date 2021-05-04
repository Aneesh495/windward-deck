//! Weather presets, time-of-day solar ephemeris, cloud layers, and runway light triggers.

use serde::{Deserialize, Serialize};
use wd_math::{AtmosphereState, Vec3, WindField};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TimeOfDayPreset {
    Dawn,
    #[default]
    Morning,
    Noon,
    GoldenHour,
    Dusk,
    Night,
}

impl TimeOfDayPreset {
    pub fn local_hour(self) -> f64 {
        match self {
            Self::Dawn => 6.0,
            Self::Morning => 9.5,
            Self::Noon => 12.5,
            Self::GoldenHour => 17.5,
            Self::Dusk => 19.2,
            Self::Night => 22.5,
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Dawn => "Dawn (06:00)",
            Self::Morning => "Morning (09:30)",
            Self::Noon => "High Noon (12:30)",
            Self::GoldenHour => "Golden Hour (17:30)",
            Self::Dusk => "Dusk (19:12)",
            Self::Night => "Night (22:30)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WeatherPreset {
    #[default]
    Clear,
    ScatteredClouds,
    Overcast,
    CrosswindGusts,
    RainMist,
    AlpineTurbulence,
}

impl WeatherPreset {
    pub fn display_name(self) -> &'static str {
        match self {
            Self::Clear => "Clear Skies",
            Self::ScatteredClouds => "Scattered Cumulus",
            Self::Overcast => "Overcast Layer",
            Self::CrosswindGusts => "Coastal Crosswind Gusts",
            Self::RainMist => "Rain & Mist",
            Self::AlpineTurbulence => "Alpine Turbulence",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WeatherCondition {
    pub preset: WeatherPreset,
    pub time_of_day: TimeOfDayPreset,
    pub local_hour_override: Option<f64>,
    pub wind: WindField,
    pub atmosphere: AtmosphereState,
    pub cloud_coverage: f32,
    pub cloud_base_m: f32,
    pub visibility_m: f32,
    pub rain_intensity: f32,
}

impl Default for WeatherCondition {
    fn default() -> Self {
        Self::from_presets(WeatherPreset::Clear, TimeOfDayPreset::Morning, 270.0)
    }
}

impl WeatherCondition {
    pub fn from_presets(
        preset: WeatherPreset,
        time_of_day: TimeOfDayPreset,
        runway_heading_deg: f64,
    ) -> Self {
        let mut wind = WindField::default();
        let mut atm = AtmosphereState::default();
        let (cloud_coverage, cloud_base_m, visibility_m, rain_intensity) = match preset {
            WeatherPreset::Clear => {
                wind.surface_from_deg = (runway_heading_deg + 20.0).rem_euclid(360.0);
                wind.surface_speed_mps = 3.0;
                wind.gust_speed_mps = 0.5;
                wind.turbulence_intensity = 0.05;
                (0.10, 2200.0, 45_000.0, 0.0)
            }
            WeatherPreset::ScatteredClouds => {
                wind.surface_from_deg = (runway_heading_deg + 35.0).rem_euclid(360.0);
                wind.surface_speed_mps = 5.5;
                wind.gust_speed_mps = 1.8;
                wind.turbulence_intensity = 0.18;
                (0.42, 1650.0, 32_000.0, 0.0)
            }
            WeatherPreset::Overcast => {
                atm = AtmosphereState::from_altimeter_inhg(29.78, -2.0);
                wind.surface_from_deg = (runway_heading_deg + 45.0).rem_euclid(360.0);
                wind.surface_speed_mps = 6.8;
                wind.gust_speed_mps = 2.4;
                wind.turbulence_intensity = 0.25;
                (0.88, 950.0, 14_000.0, 0.15)
            }
            WeatherPreset::CrosswindGusts => {
                atm = AtmosphereState::from_altimeter_inhg(29.84, 1.0);
                // Strong 70-deg crosswind component
                wind.surface_from_deg = (runway_heading_deg + 70.0).rem_euclid(360.0);
                wind.surface_speed_mps = 8.5;
                wind.gust_speed_mps = 4.2;
                wind.aloft_from_deg = (runway_heading_deg + 85.0).rem_euclid(360.0);
                wind.aloft_speed_mps = 16.0;
                wind.turbulence_intensity = 0.36;
                (0.35, 1800.0, 26_000.0, 0.0)
            }
            WeatherPreset::RainMist => {
                atm = AtmosphereState::from_altimeter_inhg(29.62, -3.0);
                wind.surface_from_deg = (runway_heading_deg + 30.0).rem_euclid(360.0);
                wind.surface_speed_mps = 7.2;
                wind.gust_speed_mps = 3.1;
                wind.turbulence_intensity = 0.32;
                (0.92, 680.0, 6_500.0, 0.78)
            }
            WeatherPreset::AlpineTurbulence => {
                atm = AtmosphereState::from_altimeter_inhg(29.95, 6.0);
                wind.surface_from_deg = (runway_heading_deg + 60.0).rem_euclid(360.0);
                wind.surface_speed_mps = 7.5;
                wind.gust_speed_mps = 4.8;
                wind.aloft_from_deg = (runway_heading_deg + 95.0).rem_euclid(360.0);
                wind.aloft_speed_mps = 21.0;
                wind.turbulence_intensity = 0.52;
                (0.45, 2900.0, 35_000.0, 0.0)
            }
        };

        Self {
            preset,
            time_of_day,
            local_hour_override: None,
            wind,
            atmosphere: atm,
            cloud_coverage,
            cloud_base_m,
            visibility_m,
            rain_intensity,
        }
    }

    pub fn effective_hour(&self) -> f64 {
        self.local_hour_override
            .unwrap_or_else(|| self.time_of_day.local_hour())
            .rem_euclid(24.0)
    }

    pub fn compute_lighting(&self) -> SkyLightingState {
        let hr = self.effective_hour();
        // Simple solar elevation curve peaking around 12:30 local
        let day_phase = ((hr - 6.0) / 12.0) * std::f64::consts::PI;
        let sun_elev_rad = (day_phase.sin() * 62.0_f64.to_radians()).clamp(-0.6, 1.15);
        let sun_azim_rad = ((hr - 6.0) / 24.0) * std::f64::consts::TAU + 1.1;

        let ce = sun_elev_rad.cos();
        let se = sun_elev_rad.sin();
        let sun_dir = Vec3::new(
            (ce * sun_azim_rad.sin()) as f32,
            se as f32,
            -(ce * sun_azim_rad.cos()) as f32,
        )
        .normalized();

        let elev_deg = sun_elev_rad.to_degrees() as f32;
        let day_factor = ((elev_deg + 4.0) / 24.0).clamp(0.0, 1.0);
        let twilight = (1.0 - (elev_deg / 12.0).abs()).clamp(0.0, 1.0);

        let zenith_clear = Vec3::new(0.03, 0.05, 0.12).lerp(Vec3::new(0.16, 0.42, 0.78), day_factor);
        let horizon_clear = Vec3::new(0.06, 0.08, 0.15)
            .lerp(Vec3::new(0.62, 0.78, 0.92), day_factor)
            .lerp(Vec3::new(0.95, 0.56, 0.30), twilight * 0.65);

        // Blend overcast/rain desaturation
        let storm_gray = Vec3::new(0.42, 0.46, 0.50) * (0.15 + 0.85 * day_factor);
        let cloud_dim = (self.cloud_coverage * 0.68).clamp(0.0, 0.78);
        let zenith_color = zenith_clear.lerp(storm_gray, cloud_dim);
        let horizon_color = horizon_clear.lerp(storm_gray * 1.15, cloud_dim);

        let sun_color = Vec3::new(1.0, 0.62, 0.35).lerp(Vec3::new(1.0, 0.97, 0.92), (elev_deg / 22.0).clamp(0.0, 1.0));
        let sun_intensity = (day_factor * (1.0 - 0.65 * self.cloud_coverage)).max(0.04);
        let ambient_intensity = (0.16 + 0.36 * day_factor) * (1.0 - 0.25 * self.rain_intensity);
        let runway_lights_on = elev_deg < 8.0 || self.visibility_m < 12_000.0;

        SkyLightingState {
            sun_dir_yup: sun_dir,
            sun_elevation_deg: elev_deg,
            sun_color: sun_color.to_array(),
            sun_intensity,
            ambient_intensity,
            sky_zenith: zenith_color.to_array(),
            sky_horizon: horizon_color.to_array(),
            fog_density: (1.0 / (self.visibility_m * 0.32)).clamp(0.000015, 0.0012),
            runway_lights_on,
            cloud_coverage: self.cloud_coverage,
            cloud_base_m: self.cloud_base_m,
            rain_intensity: self.rain_intensity,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SkyLightingState {
    pub sun_dir_yup: Vec3,
    pub sun_elevation_deg: f32,
    pub sun_color: [f32; 3],
    pub sun_intensity: f32,
    pub ambient_intensity: f32,
    pub sky_zenith: [f32; 3],
    pub sky_horizon: [f32; 3],
    pub fog_density: f32,
    pub runway_lights_on: bool,
    pub cloud_coverage: f32,
    pub cloud_base_m: f32,
    pub rain_intensity: f32,
}
