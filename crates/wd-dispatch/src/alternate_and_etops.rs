//! Alternate airport diversion planner, Equal-Time Point (ETP) & Point of Safe Return (PSR)
//! calculator, and cross-regional fuel contingency validator.

use crate::flight_release::DispatchRelease;
use serde::{Deserialize, Serialize};
use wd_aircraft::{compute_performance_card, AircraftSpec};
use wd_math::{AtmosphereState, M_TO_NM};
use wd_scenery::{all_airports, AirportSpec};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AlternateCandidate {
    pub icao: String,
    pub name: String,
    pub distance_from_dest_nm: f64,
    pub runway_length_m: f64,
    pub factored_landing_required_m: f64,
    pub diversion_fuel_required_kg: f64,
    pub diversion_ete_min: f64,
    pub suitable: bool,
    pub notes: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EqualTimePointAnalysis {
    pub route_total_nm: f64,
    pub etp_distance_from_dep_nm: f64,
    pub psr_distance_from_dep_nm: f64,
    pub outbound_gs_kt: f64,
    pub return_gs_kt: f64,
    pub recommended_alternate: Option<AlternateCandidate>,
    pub candidates_evaluated: Vec<AlternateCandidate>,
}

/// Computes Equal-Time Point (ETP), Point of Safe Return (PSR), and ranks suitable
/// alternate diversion airports for a planned dispatch release.
pub fn analyze_diversion_and_etp(
    spec: &AircraftSpec,
    release: &DispatchRelease,
) -> EqualTimePointAnalysis {
    let dest = wd_scenery::get_airport_by_icao(&release.destination_icao).ok();
    let total_nm = release.route.flight_plan.total_distance_nm.max(1.0);

    // Derive representative outbound ground speed from flight plan or cruise speed
    let mean_gs_kt = if release.route.flight_plan.total_ete_min > 1.0 {
        (total_nm / (release.route.flight_plan.total_ete_min / 60.0)).max(60.0)
    } else {
        spec.limits.vy_kt.max(85.0)
    };
    let tas_kt = release.route.flight_plan.cruise_tas_kt.max(mean_gs_kt);
    let headwind_component = (tas_kt - mean_gs_kt).clamp(-35.0, 35.0);
    let return_gs_kt = (tas_kt + headwind_component).max(55.0);

    // Standard navigation formula: ETP = (D * GS_return) / (GS_outbound + GS_return)
    let etp_nm = (total_nm * return_gs_kt) / (mean_gs_kt + return_gs_kt);

    // PSR = E * (GS_out * GS_ret) / (GS_out + GS_ret) where E is safe endurance excluding 45-min reserve
    let reserve_kg = release.route.alternate_reserve_fuel_kg;
    let usable_fuel_kg = (release.loading.evaluation.fuel_mass_kg - reserve_kg).max(0.0);
    let burn_kgph = (spec.propulsion.max_fuel_flow_kgps * 0.62 * 3600.0).max(1.0);
    let endurance_hr = if spec.propulsion.max_fuel_flow_kgps > 0.0 {
        usable_fuel_kg / burn_kgph
    } else {
        4.0
    };
    let psr_nm = (endurance_hr * (mean_gs_kt * return_gs_kt) / (mean_gs_kt + return_gs_kt)).min(total_nm);

    let mut candidates = Vec::new();
    if let Some(ref dst_ap) = dest {
        let atm = AtmosphereState::default();
        for alt_ap in all_airports() {
            if alt_ap.icao == dst_ap.icao || alt_ap.icao == release.departure_icao {
                continue;
            }
            let dist_nm = dst_ap.datum.distance_m(alt_ap.datum) * M_TO_NM;
            let alt_atm = atm.sample(alt_ap.elevation_m);
            let perf = compute_performance_card(
                spec,
                (release.loading.evaluation.total_mass_kg - release.loading.evaluation.fuel_mass_kg * 0.45)
                    .max(spec.mass.empty_mass_kg),
                &alt_atm,
                0.0,
                0.0,
            );
            let rwy = alt_ap.primary_runway();
            let factored_ldg = perf.landing_ground_roll_m * 1.67;
            let div_ete_min = (dist_nm / tas_kt.max(65.0)) * 60.0 + 12.0;
            let div_fuel_kg = (div_ete_min / 60.0) * burn_kgph;
            let rwy_ok = rwy.length_m >= factored_ldg || spec.family.is_rotorcraft();
            let remaining_at_dest_kg = (release.loading.evaluation.fuel_mass_kg - release.route.flight_plan.total_fuel_kg).max(reserve_kg);
            let fuel_ok = div_fuel_kg <= remaining_at_dest_kg + 150.0 || spec.propulsion.max_fuel_flow_kgps <= 0.0;
            let suitable = rwy_ok && fuel_ok;
            let notes = if !rwy_ok {
                format!("Runway {:.0}m shorter than factored landing {:.0}m.", rwy.length_m, factored_ldg)
            } else if !fuel_ok {
                format!("Diversion fuel {:.0} kg exceeds reserve margin.", div_fuel_kg)
            } else {
                format!("Suitable alternate ({:.0} nm from {}).", dist_nm, dst_ap.icao)
            };

            candidates.push(AlternateCandidate {
                icao: alt_ap.icao.clone(),
                name: alt_ap.name.clone(),
                distance_from_dest_nm: dist_nm,
                runway_length_m: rwy.length_m,
                factored_landing_required_m: factored_ldg,
                diversion_fuel_required_kg: div_fuel_kg,
                diversion_ete_min: div_ete_min,
                suitable,
                notes,
            });
        }
    }

    candidates.sort_by(|a, b| {
        b.suitable
            .cmp(&a.suitable)
            .then_with(|| a.distance_from_dest_nm.total_cmp(&b.distance_from_dest_nm))
    });
    let recommended_alternate = candidates.iter().find(|c| c.suitable).cloned();

    EqualTimePointAnalysis {
        route_total_nm: total_nm,
        etp_distance_from_dep_nm: etp_nm,
        psr_distance_from_dep_nm: psr_nm,
        outbound_gs_kt: mean_gs_kt,
        return_gs_kt,
        recommended_alternate,
        candidates_evaluated: candidates,
    }
}

/// Lists every airport in catalog compatible with a given aircraft's minimum runway requirement at MTOW.
pub fn find_compatible_airports(spec: &AircraftSpec) -> Vec<AirportSpec> {
    let atm = AtmosphereState::default();
    all_airports()
        .into_iter()
        .filter(|ap| {
            if spec.family.is_rotorcraft() {
                return !ap.helipads.is_empty() || !ap.runways.is_empty();
            }
            let sample = atm.sample(ap.elevation_m);
            let card = compute_performance_card(spec, spec.mass.max_takeoff_mass_kg, &sample, 0.0, 0.0);
            ap.primary_runway().length_m >= card.takeoff_50ft_distance_m * 1.15
        })
        .collect()
}
