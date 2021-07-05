//! Automatic Terminal Information Service (ATIS) phonetic broadcast formatter.

use crate::navaids::radio_frequencies_for_airport;
use serde::{Deserialize, Serialize};
use wd_scenery::{AirportSpec, MetarReport, WeatherCondition};

const PHONETIC_LETTERS: [&str; 26] = [
    "ALPHA", "BRAVO", "CHARLIE", "DELTA", "ECHO", "FOXTROT", "GOLF", "HOTEL", "INDIA", "JULIET",
    "KILO", "LIMA", "MIKE", "NOVEMBER", "OSCAR", "PAPA", "QUEBEC", "ROMEO", "SIERRA", "TANGO",
    "UNIFORM", "VICTOR", "WHISKEY", "XRAY", "YANKEE", "ZULU",
];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AtisBroadcast {
    pub airport_icao: String,
    pub info_letter: String,
    pub freq_mhz: f64,
    pub active_runway: String,
    pub metar: MetarReport,
    pub spoken_script: String,
    pub hazards_present: bool,
}

impl AtisBroadcast {
    pub fn generate(
        airport: &AirportSpec,
        weather: &WeatherCondition,
        info_index: usize,
        active_warnings: &[String],
    ) -> Self {
        let letter = PHONETIC_LETTERS[info_index % PHONETIC_LETTERS.len()].to_string();
        let metar = MetarReport::from_weather(airport, weather);
        let freqs = radio_frequencies_for_airport(&airport.icao);
        let wind_from = weather.wind.surface_from_deg;
        let mut active_rwy_des = airport.primary_runway().end_a.designator.clone();
        let mut best_headwind = f64::NEG_INFINITY;
        for rwy in &airport.runways {
            for end in [&rwy.end_a, &rwy.end_b] {
                let hw = (end.heading_true_deg - wind_from).to_radians().cos();
                if hw > best_headwind {
                    best_headwind = hw;
                    active_rwy_des = end.designator.clone();
                }
            }
        }

        let vis_phrase = if metar.visibility_sm >= 10.0 {
            "visibility one zero miles".to_string()
        } else {
            format!("visibility {:.1} miles", metar.visibility_sm)
        };
        let wind_phrase = match metar.wind_gust_kt {
            Some(g) => format!(
                "wind {:03} at {} gusts {}",
                metar.wind_dir_deg, metar.wind_speed_kt, g
            ),
            None => format!("wind {:03} at {}", metar.wind_dir_deg, metar.wind_speed_kt),
        };
        let hazard_phrase = if active_warnings.is_empty() {
            "No hazardous terminal NOTAMs.".to_string()
        } else {
            format!("Notices: {}.", active_warnings.join(". "))
        };

        let spoken_script = format!(
            "{} ATIS INFORMATION {}, TIME 2200 ZULU. {}, {}, SKY {}, TEMPERATURE {}, DEWPOINT {}, ALTIMETER {:.2}. LANDING AND DEPARTING RUNWAY {}. PAPI OPERATIONAL. {} ADVISE INITIAL CONTACT YOU HAVE INFORMATION {}. ATIS FREQ {:.2}.",
            airport.name.to_uppercase(),
            letter,
            wind_phrase.to_uppercase(),
            vis_phrase.to_uppercase(),
            metar.sky_condition,
            metar.temp_c,
            metar.dewpoint_c,
            metar.altimeter_inhg,
            active_rwy_des,
            hazard_phrase.to_uppercase(),
            letter,
            freqs.atis_mhz
        );

        Self {
            airport_icao: airport.icao.clone(),
            info_letter: letter,
            freq_mhz: freqs.atis_mhz,
            active_runway: active_rwy_des,
            metar,
            spoken_script,
            hazards_present: !active_warnings.is_empty(),
        }
    }
}
