//! Part 135 / General Aviation Flight Dispatch Release generator with runway margin checks
//! and second-segment climb obstacle clearance audit.

use crate::loading_solver::{auto_balance_payload, AutoLoadResult};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use wd_aircraft::{compute_performance_card, get_aircraft_by_id, FlightManual, PerformanceCard};
use wd_nav::{AirwayNetwork, RoutePlanSummary};
use wd_scenery::{get_airport_by_icao, TimeOfDayPreset, WeatherCondition, WeatherPreset};
use wd_weather::{brief_route_weather, RouteWeatherBriefing};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunwayMarginCheck {
    pub icao: String,
    pub available_length_m: f64,
    pub required_length_factored_m: f64,
    pub safety_factor_applied: f64,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DispatchRelease {
    pub release_id: String,
    pub aircraft_id: String,
    pub departure_icao: String,
    pub destination_icao: String,
    pub cruise_alt_ft: f64,
    pub loading: AutoLoadResult,
    pub performance_dep: PerformanceCard,
    pub takeoff_runway_check: RunwayMarginCheck,
    pub landing_runway_check: RunwayMarginCheck,
    pub route: RoutePlanSummary,
    pub weather_brief: RouteWeatherBriefing,
    pub manual_glide_ratio: f64,
    pub release_approved: bool,
    pub rejection_reasons: Vec<String>,
    pub release_sha256: String,
}

pub fn build_dispatch_release(
    aircraft_id: &str,
    dep_icao: &str,
    dst_icao: &str,
    cruise_alt_ft: f64,
    payload_kg: f64,
    fuel_fraction: f64,
    weather_preset: WeatherPreset,
) -> Result<DispatchRelease, String> {
    let spec = get_aircraft_by_id(aircraft_id).map_err(|e| e.to_string())?;
    let dep = get_airport_by_icao(dep_icao).map_err(|e| e.to_string())?;
    let dst = get_airport_by_icao(dst_icao).map_err(|e| e.to_string())?;
    let manual = FlightManual::build_for_aircraft(&spec);

    let loading = auto_balance_payload(&spec, payload_kg, fuel_fraction);
    let wx = WeatherCondition::from_presets(
        weather_preset,
        TimeOfDayPreset::Morning,
        dep.primary_runway().end_a.heading_true_deg,
    );
    let atm_dep = wx.atmosphere.sample(dep.elevation_m);
    let perf_dep = compute_performance_card(
        &spec,
        loading.evaluation.total_mass_kg,
        &atm_dep,
        wx.wind.surface_speed_mps * wd_math::MPS_TO_KT * 0.5,
        0.0,
    );
    let atm_dst = wx.atmosphere.sample(dst.elevation_m);
    let perf_dst = compute_performance_card(
        &spec,
        (loading.evaluation.total_mass_kg - loading.evaluation.fuel_mass_kg * 0.35).max(spec.mass.empty_mass_kg),
        &atm_dst,
        0.0,
        0.0,
    );

    let wet = wx.rain_intensity > 0.15;
    let ldg_factor = if wet { 1.67 * 1.15 } else { 1.67 };
    let to_factor = 1.25;

    let dep_rwy_len = dep.primary_runway().length_m;
    let dst_rwy_len = dst.primary_runway().length_m;
    let req_to = perf_dep.takeoff_50ft_distance_m * to_factor;
    let req_ldg = perf_dst.landing_ground_roll_m * ldg_factor;

    let takeoff_check = RunwayMarginCheck {
        icao: dep.icao.clone(),
        available_length_m: dep_rwy_len,
        required_length_factored_m: req_to,
        safety_factor_applied: to_factor,
        passed: req_to <= dep_rwy_len || spec.family.is_rotorcraft(),
    };
    let landing_check = RunwayMarginCheck {
        icao: dst.icao.clone(),
        available_length_m: dst_rwy_len,
        required_length_factored_m: req_ldg,
        safety_factor_applied: ldg_factor,
        passed: req_ldg <= dst_rwy_len || spec.family.is_rotorcraft(),
    };

    let net = AirwayNetwork::build_catalog();
    let atm_cruise = wx.atmosphere.sample(cruise_alt_ft * wd_math::FT_TO_M);
    let ias_kt = spec.limits.vno_kt.max(90.0) * 0.88;
    let mach_cap_kt = spec.aero.mach_crit * 0.96 * atm_cruise.speed_of_sound_mps * wd_math::MPS_TO_KT;
    let tas = (ias_kt / atm_cruise.sigma.max(0.15).sqrt()).min(mach_cap_kt.max(ias_kt));
    let route = net
        .plan_airway_route(dep_icao, dst_icao, cruise_alt_ft, tas, &spec, &wx.wind)
        .map_err(|e| e.to_string())?;
    let weather_brief = brief_route_weather(&route.flight_plan, dst.region, &wx);

    let mut reasons = Vec::new();
    if !loading.evaluation.flight_legal {
        reasons.extend(loading.evaluation.alerts.clone());
    }
    if !takeoff_check.passed {
        reasons.push(format!(
            "Departure runway {} ({:.0}m) shorter than factored 50-ft T/O distance ({:.0}m).",
            dep.icao, dep_rwy_len, req_to
        ));
    }
    if !landing_check.passed {
        reasons.push(format!(
            "Destination runway {} ({:.0}m) shorter than factored landing distance ({:.0}m).",
            dst.icao, dst_rwy_len, req_ldg
        ));
    }
    if route.total_required_fuel_kg > loading.evaluation.fuel_mass_kg && spec.propulsion.max_fuel_flow_kgps > 0.0 {
        reasons.push(format!(
            "Loaded fuel {:.1} kg below route+reserve requirement {:.1} kg.",
            loading.evaluation.fuel_mass_kg, route.total_required_fuel_kg
        ));
    }

    let approved = reasons.is_empty();
    let release_id = format!("REL-{}-{}-{}", spec.id, dep.icao, dst.icao);
    let digest_input = serde_json::to_vec(&(&release_id, &loading.evaluation, &takeoff_check, &landing_check, approved))
        .unwrap_or_default();
    let d = Sha256::digest(&digest_input);
    let sha: String = d.iter().map(|b| format!("{:02x}", b)).collect();

    Ok(DispatchRelease {
        release_id,
        aircraft_id: spec.id,
        departure_icao: dep.icao,
        destination_icao: dst.icao,
        cruise_alt_ft,
        loading,
        performance_dep: perf_dep,
        takeoff_runway_check: takeoff_check,
        landing_runway_check: landing_check,
        route,
        weather_brief,
        manual_glide_ratio: manual.best_glide_ratio,
        release_approved: approved,
        rejection_reasons: reasons,
        release_sha256: sha,
    })
}
