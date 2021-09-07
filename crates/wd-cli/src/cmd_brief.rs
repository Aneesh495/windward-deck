//! Combined preflight dispatch briefing (`windward brief`) aggregating POH/RFM, W&B,
//! density-altitude performance, multi-region airways, taxi route, and METAR/ATIS.

use wd_aircraft::{
    compute_performance_card, get_aircraft_by_id, liveries_for_aircraft, FlightManual,
    WeightBalanceManifest,
};
use wd_cockpit::{compute_nearest_airports, CasManager, EngineSystemPage};
use wd_math::{AtmosphereState, WindField};
use wd_nav::{AirwayNetwork, AtisBroadcast};
use wd_scenery::{get_airport_by_icao, TaxiNetwork, TimeOfDayPreset, WeatherCondition};
use wd_sim::{evaluate_flight_envelope, ControlInputs, FlightSimulator, SimProfile};

pub fn handle_preflight_brief(
    aircraft_id: &str,
    dep_icao: &str,
    dst_icao: &str,
    cruise_alt_ft: f64,
    weather_name: &str,
    json_out: bool,
) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft_id).map_err(|e| e.to_string())?;
    let dep = get_airport_by_icao(dep_icao).map_err(|e| e.to_string())?;
    let manual = FlightManual::build_for_aircraft(&spec);
    let wb = WeightBalanceManifest::default_for_aircraft(&spec);
    let frac = spec.fuel.default_fraction;
    let wb_eval = wb.evaluate(
        &spec,
        spec.fuel.left_capacity_kg * frac,
        spec.fuel.right_capacity_kg * frac,
        spec.fuel.aux_capacity_kg * frac,
    );

    let preset = crate::cmd_flight::parse_weather_preset(weather_name)?;
    let wx = WeatherCondition::from_presets(
        preset,
        TimeOfDayPreset::Morning,
        dep.primary_runway().end_a.heading_true_deg,
    );
    let atm_dep = wx.atmosphere.sample(dep.elevation_m);
    let perf = compute_performance_card(
        &spec,
        wb_eval.total_mass_kg,
        &atm_dep,
        wx.wind.surface_speed_mps * wd_math::MPS_TO_KT,
        0.0,
    );

    let net = AirwayNetwork::build_catalog();
    let tas = spec.limits.vno_kt.max(100.0) * 0.84;
    let route = net
        .plan_airway_route(dep_icao, dst_icao, cruise_alt_ft, tas, &spec, &wx.wind)
        .map_err(|e| e.to_string())?;

    let atis = AtisBroadcast::generate(&dep, &wx, 0, &[]);
    let taxi_net = TaxiNetwork::build_for_airport(&dep);
    let taxi_route = taxi_net.shortest_route("STAND_0", &format!("HS_{}", dep.primary_runway().end_a.designator));
    let nearest = compute_nearest_airports(dep.datum, &manual, 3000.0);
    let livery = liveries_for_aircraft(&spec).into_iter().next();

    let mut sim = FlightSimulator::new(spec.clone(), SimProfile::Assisted, AtmosphereState::default(), WindField::default(), 1)
        .map_err(|e| e.to_string())?;
    let mut cas = CasManager::default();
    let _ = sim.step_fixed(&ControlInputs::default(), &wd_sim::FlatTerrain { elevation_m: dep.elevation_m });
    cas.update(&spec, &sim.state, &sim.last_telemetry, sim.last_systems_effects.as_ref());
    let eis = EngineSystemPage::build(&spec, &manual, &sim.state, &sim.last_telemetry);
    let env = evaluate_flight_envelope(&spec, &manual, &sim.last_telemetry, wb_eval.total_mass_kg);

    if json_out {
        let obj = serde_json::json!({
            "aircraft": spec.display_name,
            "livery": livery,
            "manual": manual,
            "weight_balance": wb_eval,
            "performance": perf,
            "route": route,
            "atis": atis,
            "taxi_route": taxi_route,
            "nearest_airports": &nearest[..nearest.len().min(4)],
            "eis_snapshot": eis,
            "envelope": env,
            "cas_messages": cas.messages,
        });
        println!("{}", serde_json::to_string_pretty(&obj).map_err(|e| e.to_string())?);
    } else {
        println!(
            "=== DISPATCH BRIEF: {} ({}) {} -> {} ===",
            spec.display_name,
            livery.map(|l| l.registration).unwrap_or_else(|| "N000WD".into()),
            dep_icao,
            dst_icao
        );
        println!("ATIS {}: {}", atis.info_letter, atis.metar.raw_text);
        println!(
            "W&B: {:.1} kg (CG {:.3}m, legal={}) | DA={:.0}ft | T/O={:.0}m | LDG={:.0}m",
            wb_eval.total_mass_kg,
            wb_eval.cg_longitudinal_m,
            wb_eval.flight_legal,
            perf.density_altitude_ft,
            perf.takeoff_ground_roll_m,
            perf.landing_ground_roll_m
        );
        println!(
            "Route: {:.1} nm | ETE {:.0} min | Fuel Req {:.1} kg (sufficient={}) | Glide Ratio {:.1}:1",
            route.flight_plan.total_distance_nm,
            route.flight_plan.total_ete_min,
            route.total_required_fuel_kg,
            route.fuel_sufficient,
            manual.best_glide_ratio
        );
        if let Some((nodes, dist_m)) = taxi_route {
            let ids: Vec<_> = nodes.into_iter().map(|n| n.id).collect();
            println!("Taxi clearance path ({:.0} m): {}", dist_m, ids.join(" -> "));
        }
        println!(
            "Nearest alternates: {}",
            nearest
                .iter()
                .take(3)
                .map(|n| format!("{} ({:.0}nm)", n.icao, n.distance_nm))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
    Ok(())
}
