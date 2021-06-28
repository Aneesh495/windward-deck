//! Standard FAA/ICAO METAR weather report generator and strict validator/parser.

use crate::airports::AirportSpec;
use crate::weather::{TimeOfDayPreset, WeatherCondition, WeatherPreset};
use crate::SceneryError;
use serde::{Deserialize, Serialize};
use wd_math::{AtmosphereState, WindField, KT_TO_MPS, MPS_TO_KT, M_TO_FT};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MetarReport {
    pub station_icao: String,
    pub raw_text: String,
    pub wind_dir_deg: u16,
    pub wind_speed_kt: u16,
    pub wind_gust_kt: Option<u16>,
    pub visibility_sm: f64,
    pub ceiling_ft: Option<u32>,
    pub sky_condition: String,
    pub temp_c: i32,
    pub dewpoint_c: i32,
    pub altimeter_inhg: f64,
}

impl MetarReport {
    pub fn from_weather(airport: &AirportSpec, weather: &WeatherCondition) -> Self {
        let dir = (weather.wind.surface_from_deg.round() as i32).rem_euclid(360) as u16;
        let spd = (weather.wind.surface_speed_mps * MPS_TO_KT).round().max(0.0) as u16;
        let gust = if weather.wind.gust_speed_mps >= 2.0 {
            Some(spd + (weather.wind.gust_speed_mps * MPS_TO_KT).round() as u16)
        } else {
            None
        };
        let vis_sm = (((weather.visibility_m as f64) / 1609.344).clamp(0.5, 10.0) * 10.0).round() / 10.0;
        let base_hundreds = ((weather.cloud_base_m as f64 * M_TO_FT) / 100.0).round().max(3.0) as u32;
        let sky_code = if weather.cloud_coverage < 0.15 {
            "CLR".to_string()
        } else if weather.cloud_coverage < 0.45 {
            format!("SCT{:03}", base_hundreds)
        } else if weather.cloud_coverage < 0.80 {
            format!("BKN{:03}", base_hundreds)
        } else {
            format!("OVC{:03}", base_hundreds)
        };
        let ceiling_ft = if weather.cloud_coverage >= 0.50 {
            Some(base_hundreds * 100)
        } else {
            None
        };

        let atm = weather.atmosphere.sample(airport.elevation_m);
        let temp_c = (atm.temp_k - 273.15).round() as i32;
        let dewpoint_c = if weather.rain_intensity > 0.2 {
            temp_c - 1
        } else {
            temp_c - 6
        };
        let altim_inhg = (weather.atmosphere.sea_level_pressure_pa / wd_math::PA_PER_INHG * 100.0).round() / 100.0;
        let altim_hundredths = (altim_inhg * 100.0).round() as u32;

        let wind_str = match gust {
            Some(g) => format!("{:03}{:02}G{:02}KT", dir, spd, g),
            None => format!("{:03}{:02}KT", dir, spd),
        };
        let wx_phenom = if weather.rain_intensity > 0.3 { " -RA BR" } else { "" };
        let vis_str = if vis_sm >= 10.0 {
            "10SM".to_string()
        } else {
            format!("{:.1}SM", vis_sm)
        };
        let hr = weather.effective_hour().floor() as u32;
        let min = ((weather.effective_hour().fract()) * 60.0).round() as u32 % 60;

        let raw_text = format!(
            "{} 22{:02}{:02}Z {} {}{} {} {:02}/{:02} A{:04}",
            airport.icao,
            hr,
            min,
            wind_str,
            vis_str,
            wx_phenom,
            sky_code,
            temp_c.max(0),
            dewpoint_c.max(0),
            altim_hundredths
        );

        Self {
            station_icao: airport.icao.clone(),
            raw_text,
            wind_dir_deg: dir,
            wind_speed_kt: spd,
            wind_gust_kt: gust,
            visibility_sm: vis_sm,
            ceiling_ft,
            sky_condition: sky_code,
            temp_c,
            dewpoint_c,
            altimeter_inhg: altim_inhg,
        }
    }

    pub fn parse(raw: &str) -> Result<Self, SceneryError> {
        let tokens: Vec<&str> = raw.split_whitespace().collect();
        if tokens.len() < 6 {
            return Err(SceneryError::InvalidConfig(
                "METAR string too short; expected ICAO TIME WIND VIS SKY TEMP/DEW ALTIM".into(),
            ));
        }
        let icao = tokens[0].to_ascii_uppercase();
        if icao.len() != 4 {
            return Err(SceneryError::InvalidConfig(format!(
                "invalid METAR station ICAO '{}'",
                icao
            )));
        }
        let mut wind_dir = 0u16;
        let mut wind_spd = 0u16;
        let mut wind_gust = None;
        let mut vis_sm = 10.0;
        let mut sky_cond = "CLR".to_string();
        let mut ceiling_ft = None;
        let mut temp_c = 15;
        let mut dew_c = 8;
        let mut altim = 29.92;

        for tok in &tokens[1..] {
            if tok.ends_with("KT") && tok.len() >= 7 {
                wind_dir = tok[0..3]
                    .parse::<u16>()
                    .map_err(|_| SceneryError::InvalidConfig("invalid METAR wind dir".into()))?;
                if let Some(g_pos) = tok.find('G') {
                    wind_spd = tok[3..g_pos]
                        .parse::<u16>()
                        .map_err(|_| SceneryError::InvalidConfig("invalid METAR wind spd".into()))?;
                    let g_val = tok[g_pos + 1..tok.len() - 2]
                        .parse::<u16>()
                        .map_err(|_| SceneryError::InvalidConfig("invalid METAR gust".into()))?;
                    wind_gust = Some(g_val);
                } else {
                    wind_spd = tok[3..tok.len() - 2]
                        .parse::<u16>()
                        .map_err(|_| SceneryError::InvalidConfig("invalid METAR wind spd".into()))?;
                }
            } else if tok.ends_with("SM") {
                vis_sm = tok[..tok.len() - 2]
                    .parse::<f64>()
                    .map_err(|_| SceneryError::InvalidConfig("invalid METAR visibility".into()))?;
            } else if tok.starts_with("CLR")
                || tok.starts_with("FEW")
                || tok.starts_with("SCT")
                || tok.starts_with("BKN")
                || tok.starts_with("OVC")
            {
                sky_cond = (*tok).to_string();
                if tok.len() == 6 {
                    if let Ok(hundreds) = tok[3..6].parse::<u32>() {
                        if tok.starts_with("BKN") || tok.starts_with("OVC") {
                            ceiling_ft = Some(hundreds * 100);
                        }
                    }
                }
            } else if tok.contains('/') && tok.len() >= 5 {
                let parts: Vec<&str> = tok.split('/').collect();
                if parts.len() == 2 {
                    if let (Ok(t), Ok(d)) = (
                        parts[0].replace('M', "-").parse::<i32>(),
                        parts[1].replace('M', "-").parse::<i32>(),
                    ) {
                        temp_c = t;
                        dew_c = d;
                    }
                }
            } else if tok.starts_with('A') && tok.len() == 5 {
                let val = tok[1..5]
                    .parse::<u32>()
                    .map_err(|_| SceneryError::InvalidConfig("invalid METAR altimeter".into()))?;
                altim = val as f64 / 100.0;
            }
        }

        Ok(Self {
            station_icao: icao,
            raw_text: raw.trim().to_string(),
            wind_dir_deg: wind_dir % 360,
            wind_speed_kt: wind_spd,
            wind_gust_kt: wind_gust,
            visibility_sm: vis_sm,
            ceiling_ft,
            sky_condition: sky_cond,
            temp_c,
            dewpoint_c: dew_c,
            altimeter_inhg: altim,
        })
    }

    pub fn to_weather_condition(&self, time: TimeOfDayPreset) -> WeatherCondition {
        let mut wind = WindField::default();
        wind.surface_from_deg = self.wind_dir_deg as f64;
        wind.surface_speed_mps = self.wind_speed_kt as f64 * KT_TO_MPS;
        wind.gust_speed_mps = self
            .wind_gust_kt
            .map(|g| g.saturating_sub(self.wind_speed_kt) as f64 * KT_TO_MPS)
            .unwrap_or(0.0);
        wind.aloft_from_deg = (wind.surface_from_deg + 15.0).rem_euclid(360.0);
        wind.aloft_speed_mps = (wind.surface_speed_mps * 1.6).max(5.0);
        wind.turbulence_intensity = if wind.gust_speed_mps > 2.5 { 0.38 } else { 0.12 };

        let cloud_coverage = if self.sky_condition.starts_with("OVC") {
            0.90
        } else if self.sky_condition.starts_with("BKN") {
            0.70
        } else if self.sky_condition.starts_with("SCT") {
            0.40
        } else {
            0.08
        };
        let cloud_base_m = self.ceiling_ft.unwrap_or(5500) as f32 * 0.3048;
        let visibility_m = (self.visibility_sm * 1609.344) as f32;
        let rain_intensity = if self.raw_text.contains("RA") { 0.72 } else { 0.0 };

        WeatherCondition {
            preset: if rain_intensity > 0.2 {
                WeatherPreset::RainMist
            } else if wind.gust_speed_mps > 3.0 {
                WeatherPreset::CrosswindGusts
            } else if cloud_coverage > 0.8 {
                WeatherPreset::Overcast
            } else if cloud_coverage > 0.3 {
                WeatherPreset::ScatteredClouds
            } else {
                WeatherPreset::Clear
            },
            time_of_day: time,
            local_hour_override: None,
            wind,
            atmosphere: AtmosphereState::from_altimeter_inhg(
                self.altimeter_inhg,
                (self.temp_c as f64 - 15.0).clamp(-35.0, 35.0),
            ),
            cloud_coverage,
            cloud_base_m,
            visibility_m,
            rain_intensity,
        }
    }
}
