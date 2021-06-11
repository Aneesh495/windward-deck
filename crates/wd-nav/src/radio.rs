//! Dual NAV/COM radio stack, VOR/ILS CDI & glideslope needle solver, DME, and transponder.

use crate::navaids::{all_navaids, NavaidKind, NavaidSpec};
use crate::NavError;
use serde::{Deserialize, Serialize};
use wd_math::{wrap_360, wrap_pi, GeoPoint, M_TO_NM};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToFromFlag {
    #[default]
    Off,
    To,
    From,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TransponderMode {
    Off,
    Standby,
    #[default]
    AltModeC,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CdiState {
    pub tuned_ident: Option<String>,
    pub tuned_kind: Option<NavaidKind>,
    pub obs_deg: f64,
    /// Lateral deflection normalized `[-1.0, 1.0]` (full scale = 10 deg VOR, 2.5 deg ILS LOC).
    pub lateral_deflection_norm: f64,
    /// Vertical glideslope deflection normalized `[-1.0, 1.0]` (positive = needle up / aircraft below slope).
    pub glideslope_deflection_norm: Option<f64>,
    pub to_from: ToFromFlag,
    pub dme_distance_nm: Option<f64>,
    pub bearing_to_station_mag_deg: Option<f64>,
    pub in_range: bool,
}

impl Default for CdiState {
    fn default() -> Self {
        Self {
            tuned_ident: None,
            tuned_kind: None,
            obs_deg: 360.0,
            lateral_deflection_norm: 0.0,
            glideslope_deflection_norm: None,
            to_from: ToFromFlag::Off,
            dme_distance_nm: None,
            bearing_to_station_mag_deg: None,
            in_range: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavComRadioStack {
    pub com1_active_mhz: f64,
    pub com1_standby_mhz: f64,
    pub nav1_active_mhz: f64,
    pub nav1_standby_mhz: f64,
    pub nav1_obs_deg: f64,
    pub nav2_active_mhz: f64,
    pub nav2_standby_mhz: f64,
    pub nav2_obs_deg: f64,
    pub transponder_code: u16,
    pub transponder_mode: TransponderMode,
    pub audio_ident_enabled: bool,
}

impl Default for NavComRadioStack {
    fn default() -> Self {
        Self {
            com1_active_mhz: 120.20,
            com1_standby_mhz: 128.65,
            nav1_active_mhz: 110.60,
            nav1_standby_mhz: 109.30,
            nav1_obs_deg: 163.0,
            nav2_active_mhz: 116.80,
            nav2_standby_mhz: 113.00,
            nav2_obs_deg: 360.0,
            transponder_code: 1200,
            transponder_mode: TransponderMode::AltModeC,
            audio_ident_enabled: true,
        }
    }
}

impl NavComRadioStack {
    pub fn tune_nav1(&mut self, freq_mhz: f64, obs_deg: f64) -> Result<(), NavError> {
        if !(108.0..=117.95).contains(&freq_mhz) || !freq_mhz.is_finite() {
            return Err(NavError::InvalidFrequency { freq_mhz });
        }
        self.nav1_active_mhz = freq_mhz;
        self.nav1_obs_deg = wrap_360(obs_deg);
        Ok(())
    }

    pub fn tune_com1(&mut self, freq_mhz: f64) -> Result<(), NavError> {
        if !(118.0..=136.975).contains(&freq_mhz) || !freq_mhz.is_finite() {
            return Err(NavError::InvalidFrequency { freq_mhz });
        }
        self.com1_active_mhz = freq_mhz;
        Ok(())
    }

    pub fn swap_nav1(&mut self) {
        std::mem::swap(&mut self.nav1_active_mhz, &mut self.nav1_standby_mhz);
    }

    pub fn swap_com1(&mut self) {
        std::mem::swap(&mut self.com1_active_mhz, &mut self.com1_standby_mhz);
    }

    pub fn set_squawk(&mut self, code: u16) -> Result<(), NavError> {
        let mut c = code;
        for _ in 0..4 {
            if c % 10 > 7 {
                return Err(NavError::InvalidFlightPlan(format!(
                    "transponder squawk {} contains non-octal digit",
                    code
                )));
            }
            c /= 10;
        }
        if code > 7777 {
            return Err(NavError::InvalidFlightPlan("squawk out of range".into()));
        }
        self.transponder_code = code;
        Ok(())
    }

    pub fn evaluate_nav1(&self, aircraft_geo: GeoPoint) -> CdiState {
        evaluate_receiver(self.nav1_active_mhz, self.nav1_obs_deg, aircraft_geo)
    }

    pub fn evaluate_nav2(&self, aircraft_geo: GeoPoint) -> CdiState {
        evaluate_receiver(self.nav2_active_mhz, self.nav2_obs_deg, aircraft_geo)
    }
}

pub fn evaluate_receiver(freq_mhz: f64, obs_deg: f64, aircraft_geo: GeoPoint) -> CdiState {
    let navaids = all_navaids();
    let best = navaids
        .into_iter()
        .filter(|n| (n.freq_mhz - freq_mhz).abs() < 0.02)
        .min_by(|a, b| {
            a.position
                .distance_m(aircraft_geo)
                .partial_cmp(&b.position.distance_m(aircraft_geo))
                .unwrap_or(std::cmp::Ordering::Equal)
        });

    let Some(station) = best else {
        return CdiState {
            obs_deg: wrap_360(obs_deg),
            ..Default::default()
        };
    };

    compute_cdi_for_station(&station, obs_deg, aircraft_geo)
}

pub fn compute_cdi_for_station(station: &NavaidSpec, obs_deg: f64, aircraft_geo: GeoPoint) -> CdiState {
    let horiz_m = aircraft_geo.distance_m(station.position);
    let d_alt_m = aircraft_geo.alt_m - station.position.alt_m;
    let slant_nm = (horiz_m.hypot(d_alt_m)) * M_TO_NM;

    if slant_nm > station.range_nm {
        return CdiState {
            tuned_ident: Some(station.ident.clone()),
            tuned_kind: Some(station.kind),
            obs_deg: wrap_360(obs_deg),
            in_range: false,
            ..Default::default()
        };
    }

    let true_brg_to_station = aircraft_geo.bearing_deg(station.position);
    let mag_brg_to_station = wrap_360(true_brg_to_station - station.magnetic_variation_deg);

    if station.kind == NavaidKind::IlsLocalizer {
        let front_crs = station.front_course_mag_deg.unwrap_or(obs_deg);
        let rad_err = wrap_pi((mag_brg_to_station - front_crs).to_radians()).to_degrees();
        let lateral = (rad_err / 2.5).clamp(-1.0, 1.0);
        let gs_norm = station.glideslope_deg.map(|gs_deg| {
            let horiz_safe = horiz_m.max(50.0);
            let angle_deg = (d_alt_m / horiz_safe).atan().to_degrees();
            // Positive = aircraft is below glideslope (needle points UP)
            ((gs_deg - angle_deg) / 0.7).clamp(-1.0, 1.0)
        });
        CdiState {
            tuned_ident: Some(station.ident.clone()),
            tuned_kind: Some(station.kind),
            obs_deg: wrap_360(front_crs),
            lateral_deflection_norm: lateral,
            glideslope_deflection_norm: gs_norm,
            to_from: ToFromFlag::To,
            dme_distance_nm: Some(slant_nm),
            bearing_to_station_mag_deg: Some(mag_brg_to_station),
            in_range: true,
        }
    } else {
        let err_deg = wrap_pi((mag_brg_to_station - obs_deg).to_radians()).to_degrees();
        let (to_from, cdi_err) = if err_deg.abs() <= 90.0 {
            (ToFromFlag::To, err_deg)
        } else {
            let rec_err = wrap_pi((mag_brg_to_station + 180.0 - obs_deg).to_radians()).to_degrees();
            (ToFromFlag::From, rec_err)
        };
        let lateral = (cdi_err / 10.0).clamp(-1.0, 1.0);
        CdiState {
            tuned_ident: Some(station.ident.clone()),
            tuned_kind: Some(station.kind),
            obs_deg: wrap_360(obs_deg),
            lateral_deflection_norm: lateral,
            glideslope_deflection_norm: None,
            to_from,
            dme_distance_nm: Some(slant_nm),
            bearing_to_station_mag_deg: Some(mag_brg_to_station),
            in_range: true,
        }
    }
}
