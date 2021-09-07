//! Aviation AIRMET / SIGMET hazard bulletin generator and enroute flight-plan scanner.

use crate::met_grid::SpatialWeatherField;
use crate::precipitation::{evaluate_icing_hazard, IcingSeverity};
use serde::{Deserialize, Serialize};
use wd_nav::FlightPlan;
use wd_scenery::{RegionId, WeatherCondition};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HazardBulletinKind {
    AirmetTangoTurbulence,
    AirmetZuluIcing,
    AirmetSierraIfrMountainObscuration,
    SigmetConvectiveWindshear,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WeatherHazardBulletin {
    pub id: String,
    pub region: RegionId,
    pub kind: HazardBulletinKind,
    pub floor_ft: f64,
    pub ceiling_ft: f64,
    pub headline: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteWeatherBriefing {
    pub departure: String,
    pub destination: String,
    pub cruise_alt_ft: f64,
    pub freezing_level_ft: f64,
    pub cruise_icing_risk: IcingSeverity,
    pub max_headwind_kt: f64,
    pub active_bulletins: Vec<WeatherHazardBulletin>,
}

pub fn generate_bulletins_for_region(
    region: RegionId,
    wx: &WeatherCondition,
) -> Vec<WeatherHazardBulletin> {
    let mut out = Vec::new();
    let max_spd_kt = (wx.wind.surface_speed_mps.max(wx.wind.gust_speed_mps)) * wd_math::MPS_TO_KT;
    if max_spd_kt >= 18.0 || wx.wind.turbulence_intensity > 0.25 {
        out.push(WeatherHazardBulletin {
            id: format!("WA-TANGO-{:?}", region),
            region,
            kind: HazardBulletinKind::AirmetTangoTurbulence,
            floor_ft: 0.0,
            ceiling_ft: 14_000.0,
            headline: format!(
                "AIRMET TANGO: Moderate low-level turbulence and surface gusts to {:.0} kt.",
                max_spd_kt
            ),
        });
    }
    if wx.cloud_coverage >= 0.65 && wx.visibility_m < 8500.0 {
        out.push(WeatherHazardBulletin {
            id: format!("WA-SIERRA-{:?}", region),
            region,
            kind: HazardBulletinKind::AirmetSierraIfrMountainObscuration,
            floor_ft: 0.0,
            ceiling_ft: 9000.0,
            headline: "AIRMET SIERRA: Mountain obscuration and marginal VFR/IFR ceilings.".into(),
        });
    }
    let grid = SpatialWeatherField::from_surface(
        wx.wind.surface_from_deg,
        wx.wind.surface_speed_mps * wd_math::MPS_TO_KT,
        wx.wind.gust_speed_mps * wd_math::MPS_TO_KT,
        wx.atmosphere,
    );
    let fzl = grid.freezing_level_ft();
    if wx.rain_intensity > 0.1 || (wx.cloud_coverage > 0.5 && fzl < 12_000.0) {
        out.push(WeatherHazardBulletin {
            id: format!("WA-ZULU-{:?}", region),
            region,
            kind: HazardBulletinKind::AirmetZuluIcing,
            floor_ft: fzl.max(500.0),
            ceiling_ft: 18_000.0,
            headline: format!("AIRMET ZULU: Light-to-moderate rime icing above {:.0} ft MSL.", fzl),
        });
    }
    if wx.wind.gust_speed_mps >= 12.0 && wx.rain_intensity >= 0.4 {
        out.push(WeatherHazardBulletin {
            id: format!("WS-CONV-{:?}", region),
            region,
            kind: HazardBulletinKind::SigmetConvectiveWindshear,
            floor_ft: 0.0,
            ceiling_ft: 24_000.0,
            headline: "CONVECTIVE SIGMET: Strong outflow windshear possible near surface.".into(),
        });
    }
    out
}

pub fn brief_route_weather(
    plan: &FlightPlan,
    region: RegionId,
    wx: &WeatherCondition,
) -> RouteWeatherBriefing {
    let grid = SpatialWeatherField::from_surface(
        wx.wind.surface_from_deg,
        wx.wind.surface_speed_mps * wd_math::MPS_TO_KT,
        wx.wind.gust_speed_mps * wd_math::MPS_TO_KT,
        wx.atmosphere,
    );
    let fzl = grid.freezing_level_ft();
    let atm_crz = wx.atmosphere.sample(plan.cruise_alt_ft * 0.3048);
    let cloud_base_ft = wx.cloud_base_m as f64 * wd_math::M_TO_FT;
    let in_cloud = wx.cloud_coverage > 0.4 && plan.cruise_alt_ft >= cloud_base_ft && plan.cruise_alt_ft <= cloud_base_ft + 4000.0;
    let ice = evaluate_icing_hazard(&atm_crz, in_cloud, (wx.rain_intensity as f64) * 0.8 + 0.35);

    let bulletins = generate_bulletins_for_region(region, wx);
    let mut max_hw = 0.0_f64;
    for leg in &plan.legs {
        let w_ned = grid.sample_wind_ned(
            wd_math::DVec3::new(0.0, 0.0, -(plan.cruise_alt_ft * 0.3048)),
            plan.cruise_alt_ft * 0.3048,
            0.0,
        );
        let spd_kt = w_ned.x.hypot(w_ned.y) * wd_math::MPS_TO_KT;
        let angle = (leg.desired_track_true_deg - (w_ned.y.atan2(w_ned.x).to_degrees()))
            .to_radians();
        let hw = -spd_kt * angle.cos();
        max_hw = max_hw.max(hw);
    }

    RouteWeatherBriefing {
        departure: plan.departure_icao.clone(),
        destination: plan.destination_icao.clone(),
        cruise_alt_ft: plan.cruise_alt_ft,
        freezing_level_ft: fzl,
        cruise_icing_risk: ice.severity,
        max_headwind_kt: max_hw,
        active_bulletins: bulletins,
    }
}
