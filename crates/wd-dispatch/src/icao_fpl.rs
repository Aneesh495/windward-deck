//! Standard ICAO Flight Plan (FPL-...) message formatter from solved RoutePlanSummary.

use crate::flight_release::DispatchRelease;

pub fn format_icao_fpl(callsign: &str, release: &DispatchRelease, equip_code: &str) -> String {
    let ete_tot = release.route.flight_plan.total_ete_min.round() as u32;
    let hh = ete_tot / 60;
    let mm = ete_tot % 60;
    let wp_chain: Vec<String> = release
        .route
        .flight_plan
        .waypoints
        .iter()
        .skip(1)
        .take(release.route.flight_plan.waypoints.len().saturating_sub(2))
        .map(|w| w.ident.clone())
        .collect();
    let route_str = if wp_chain.is_empty() {
        "DCT".to_string()
    } else {
        wp_chain.join(" ")
    };

    let ac_type = match release.aircraft_id.as_str() {
        "wd172_skycrest" => "C172",
        "wd208_caravaner" => "C208",
        "wd24_albatross" => "GLID",
        "wd750_meridian" => "C750",
        "wd22_sparrowhawk" => "R22",
        _ => "B412",
    };

    format!(
        "(FPL-{}-IS\n-{}/L-{}/C\n-{}1200\n-N{:04}A{:03} {}\n-{}{:02}{:02}\n-PBN/B2D2 DOF/260101 RMK/WINDWARD SIM DISPATCH)",
        callsign.to_ascii_uppercase(),
        ac_type,
        equip_code,
        release.departure_icao,
        release.route.flight_plan.cruise_tas_kt.round() as u32,
        (release.cruise_alt_ft / 100.0).round() as u32,
        route_str,
        release.destination_icao,
        hh,
        mm
    )
}
