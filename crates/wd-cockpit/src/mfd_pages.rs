//! G1000-style Multi-Function Display (MFD) Engine System (EIS), Trip Planning,
//! and Nearest Airport glide-reachability calculators.

use crate::instruments::CockpitInstruments;
use serde::{Deserialize, Serialize};
use wd_aircraft::{AircraftSpec, EngineKind, FlightManual};
use wd_math::{wrap_360, GeoPoint, M_TO_NM};
use wd_scenery::{all_airports, AirportSpec};
use wd_sim::{RigidBodyState, SimTelemetry};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EngineSystemPage {
    pub aircraft_id: String,
    pub engine_kind: EngineKind,
    pub power_pct: f64,
    pub rpm_or_n1_pct: f64,
    pub rotor_rpm_pct: f64,
    pub egt_or_itt_c: f64,
    pub cht_or_oil_c: f64,
    pub oil_psi: f64,
    pub fuel_flow_kgph: f64,
    pub fuel_left_kg: f64,
    pub fuel_right_kg: f64,
    pub fuel_aux_kg: f64,
    pub endurance_hours: f64,
    pub range_ring_nm: f64,
    pub bus_volts: f64,
    pub glideslope_reach_nm: f64,
}

impl EngineSystemPage {
    pub fn build(
        spec: &AircraftSpec,
        manual: &FlightManual,
        state: &RigidBodyState,
        tel: &SimTelemetry,
    ) -> Self {
        let pwr = (tel.engine_power_pct / 100.0).clamp(0.0, 1.0);
        let (egt_c, cht_c, oil_psi) = match spec.propulsion.kind {
            EngineKind::PistonProp | EngineKind::PistonRotor => (
                320.0 + pwr * 440.0,
                95.0 + pwr * 115.0,
                if pwr > 0.05 { 55.0 + pwr * 25.0 } else { 15.0 },
            ),
            EngineKind::Turboprop | EngineKind::TurboshaftRotor => (
                410.0 + pwr * 365.0,
                75.0 + pwr * 32.0,
                if pwr > 0.05 { 62.0 + pwr * 18.0 } else { 12.0 },
            ),
            EngineKind::Turbofan => (
                380.0 + pwr * 470.0,
                82.0 + pwr * 28.0,
                if pwr > 0.05 { 68.0 + pwr * 22.0 } else { 18.0 },
            ),
            EngineKind::UnpoweredGlider => (15.0, 15.0, 0.0),
        };

        let ff = tel.fuel_flow_kgph.max(0.0);
        let total_fuel = state.total_fuel_kg();
        let endurance_hr = if ff > 0.2 { (total_fuel / ff).min(18.0) } else { 0.0 };
        let gs = tel.ground_speed_kt.max(tel.tas_kt);
        let range_nm = endurance_hr * gs;

        Self {
            aircraft_id: spec.id.clone(),
            engine_kind: spec.propulsion.kind,
            power_pct: tel.engine_power_pct,
            rpm_or_n1_pct: if spec.family.is_rotorcraft() {
                tel.rotor_rpm_pct
            } else {
                (state.prop_rpm / 2700.0 * 100.0).clamp(0.0, 110.0)
            },
            rotor_rpm_pct: tel.rotor_rpm_pct,
            egt_or_itt_c: egt_c,
            cht_or_oil_c: cht_c,
            oil_psi,
            fuel_flow_kgph: ff,
            fuel_left_kg: state.fuel_left_kg,
            fuel_right_kg: state.fuel_right_kg,
            fuel_aux_kg: state.fuel_aux_kg,
            endurance_hours: endurance_hr,
            range_ring_nm: range_nm,
            bus_volts: state.bus_volts,
            glideslope_reach_nm: manual.max_glide_range_nm(tel.altitude_agl_ft),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NearestAirportEntry {
    pub icao: String,
    pub name: String,
    pub bearing_true_deg: f64,
    pub distance_nm: f64,
    pub longest_runway_m: f64,
    pub elevation_ft: f64,
    pub within_glide_range: bool,
}

/// Computes sorted nearest shipped airports from current `own_geo`, including unpowered glide reachability.
pub fn compute_nearest_airports(
    own_geo: GeoPoint,
    manual: &FlightManual,
    agl_ft: f64,
) -> Vec<NearestAirportEntry> {
    let glide_nm = manual.max_glide_range_nm(agl_ft);
    let mut out: Vec<NearestAirportEntry> = all_airports()
        .into_iter()
        .map(|ap: AirportSpec| {
            let dist_nm = own_geo.distance_m(ap.datum) * M_TO_NM;
            let brg = compute_bearing_deg(own_geo, ap.datum);
            let max_rwy = ap
                .runways
                .iter()
                .map(|r| r.length_m)
                .fold(0.0_f64, f64::max);
            NearestAirportEntry {
                icao: ap.icao,
                name: ap.name,
                bearing_true_deg: brg,
                distance_nm: dist_nm,
                longest_runway_m: max_rwy,
                elevation_ft: ap.elevation_m * wd_math::M_TO_FT,
                within_glide_range: dist_nm <= glide_nm,
            }
        })
        .collect();
    out.sort_by(|a, b| a.distance_nm.partial_cmp(&b.distance_nm).unwrap());
    out
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TripPerformanceSummary {
    pub ground_speed_kt: f64,
    pub true_airspeed_kt: f64,
    pub mach: f64,
    pub vsi_fpm: f64,
    pub specific_range_nm_per_kg: f64,
}

impl TripPerformanceSummary {
    pub fn from_instruments(inst: &CockpitInstruments, tel: &SimTelemetry) -> Self {
        let ff = tel.fuel_flow_kgph.max(0.01);
        let sr = if tel.fuel_flow_kgph > 0.5 {
            tel.tas_kt / ff
        } else {
            0.0
        };
        Self {
            ground_speed_kt: tel.ground_speed_kt,
            true_airspeed_kt: inst.tas_kt,
            mach: inst.mach,
            vsi_fpm: inst.vsi_fpm,
            specific_range_nm_per_kg: sr,
        }
    }
}

fn compute_bearing_deg(from: GeoPoint, to: GeoPoint) -> f64 {
    let lat1 = from.lat_deg.to_radians();
    let lat2 = to.lat_deg.to_radians();
    let dlon = (to.lon_deg - from.lon_deg).to_radians();
    let y = dlon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * dlon.cos();
    wrap_360(y.atan2(x).to_degrees())
}
