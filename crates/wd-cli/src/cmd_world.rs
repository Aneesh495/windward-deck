//! World, navigation, ATC, calibration, provenance, map, and hardware matrix CLI handlers.

use std::path::Path;
use wd_aircraft::get_aircraft_by_id;
use wd_atc::{evaluate_tcas, AtcController, TrafficPatternManager};
use wd_controls::{
    diagnose_axis_curve, CalibrationWizard, ControlAxis, ControlBindingProfile,
    HardwarePresetTemplate,
};
use wd_math::{DVec3, WindField};
use wd_nav::{
    all_navaids, compute_dme_arc_steer_deg, procedures_for_airport, radio_frequencies_for_airport,
    AirwayNetwork, AtisBroadcast, HoldTurnDirection, HoldingPatternSpec,
};
use wd_scenery::{
    all_airports, get_airport_by_icao, render_sectional_chart_rgba, ChartRenderOptions,
    ChartWaypointOverlay, CorridorWorld, HardwareSpecRecommendation, MetarReport, SceneryWorld,
    StreamingBudget, TerrainStreamer, TimeOfDayPreset, WeatherPreset,
};
use wd_verify::ProvenanceManifest;

pub fn handle_map(
    dep_icao: &str,
    dst_icao: Option<&str>,
    out_png: &Path,
    width: u32,
    height: u32,
) -> Result<(), String> {
    let dep = get_airport_by_icao(dep_icao).map_err(|e| e.to_string())?;
    let world = SceneryWorld::for_airport(dep.clone());
    let corridor = if let Some(d_icao) = dst_icao {
        let dst = get_airport_by_icao(d_icao).map_err(|e| e.to_string())?;
        Some(CorridorWorld::between_airports(dep.clone(), dst))
    } else {
        None
    };

    let mut opts = ChartRenderOptions::default();
    opts.width_px = width.max(128);
    opts.height_px = height.max(128);
    opts.ownship_alt_msl_m = dep.elevation_m + 600.0;
    if let Some(c) = &corridor {
        opts.radius_m = (c.corridor_length_m * 0.6).max(20_000.0);
        opts.route_waypoints.push(ChartWaypointOverlay {
            ident: dep.icao.clone(),
            north_m: 0.0,
            east_m: 0.0,
        });
        opts.route_waypoints.push(ChartWaypointOverlay {
            ident: c.dst_world.airport.icao.clone(),
            north_m: c.dst_center_ned_m[0],
            east_m: c.dst_center_ned_m[1],
        });
    }

    let chart = render_sectional_chart_rgba(
        &world,
        corridor.as_ref(),
        DVec3::ZERO,
        DVec3::new(150.0, 80.0, -opts.ownship_alt_msl_m),
        dep.primary_runway().end_a.heading_true_deg,
        &[DVec3::ZERO, DVec3::new(150.0, 80.0, -opts.ownship_alt_msl_m)],
        &opts,
    );

    if let Some(parent) = out_png.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let f = std::fs::File::create(out_png).map_err(|e| e.to_string())?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), chart.width_px, chart.height_px);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().map_err(|e| e.to_string())?;
    writer.write_image_data(&chart.rgba).map_err(|e| e.to_string())?;

    println!(
        "Rendered offline sectional chart ({}x{}, elev {:.0}..{:.0}m, TAWS red={} amber={}) -> {:?}",
        chart.width_px, chart.height_px, chart.min_terrain_m, chart.max_terrain_m, chart.taws_red_pixels, chart.taws_amber_pixels, out_png
    );
    Ok(())
}

pub fn handle_scenery(icao: Option<&str>, json_out: bool) -> Result<(), String> {
    if let Some(code) = icao {
        let ap = get_airport_by_icao(code).map_err(|e| e.to_string())?;
        let world = SceneryWorld::for_airport(ap.clone());
        let mut streamer = TerrainStreamer::new(StreamingBudget::default());
        streamer.preload_around(&world, DVec3::ZERO);
        let seam = streamer.audit_seam_continuity();
        let props = world.generate_props();
        if json_out {
            let v = serde_json::json!({
                "airport": ap,
                "seam_error_m": seam,
                "prop_count": props.len(),
                "streaming": streamer.telemetry,
            });
            println!("{}", serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?);
        } else {
            println!(
                "{} - {} ({:?}) elev={:.1}m runways={} props={} seam_err={:.6}m",
                ap.icao,
                ap.name,
                ap.region,
                ap.elevation_m,
                ap.runways.len(),
                props.len(),
                seam
            );
        }
    } else {
        let aps = all_airports();
        if json_out {
            println!("{}", serde_json::to_string_pretty(&aps).map_err(|e| e.to_string())?);
        } else {
            println!("{:<6} {:<30} {:<22} {:>8}", "ICAO", "NAME", "REGION", "ELEV(m)");
            for ap in aps {
                println!(
                    "{:<6} {:<30} {:<22} {:>8.1}",
                    ap.icao,
                    ap.name,
                    format!("{:?}", ap.region),
                    ap.elevation_m
                );
            }
        }
    }
    Ok(())
}

pub fn handle_nav(dep: &str, dst: &str, aircraft_id: &str, alt_ft: f64, json_out: bool) -> Result<(), String> {
    let spec = get_aircraft_by_id(aircraft_id).map_err(|e| e.to_string())?;
    let net = AirwayNetwork::build_catalog();
    let tas = spec.limits.vno_kt.max(105.0) * 0.85;
    let route = net
        .plan_airway_route(dep, dst, alt_ft, tas, &spec, &WindField::default())
        .map_err(|e| e.to_string())?;
    let procs = procedures_for_airport(dst);

    if json_out {
        let v = serde_json::json!({ "route": route, "destination_procedures": procs });
        println!("{}", serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Route {} -> {} via [{}] | Dist={:.1} NM | ETE={:.1} min | Fuel={:.1} kg (Reserve {:.1} kg) | MagVar Dep/Dst={:+.1}/{:+.1} deg",
            route.flight_plan.departure_icao,
            route.flight_plan.destination_icao,
            route.airway_hops.join(" -> "),
            route.flight_plan.total_distance_nm,
            route.flight_plan.total_ete_min,
            route.total_required_fuel_kg,
            route.alternate_reserve_fuel_kg,
            route.magnetic_variation_dep_deg,
            route.magnetic_variation_dst_deg
        );
        for leg in &route.flight_plan.legs {
            println!(
                "  {} -> {:<6} {:.1}nm  TRK {:03.0}  HDG {:03.0}  GS {:.0}kt  {:.1}min",
                leg.from.ident, leg.to.ident, leg.distance_nm, leg.desired_track_true_deg, leg.heading_true_deg, leg.ground_speed_kt, leg.ete_min
            );
        }
        if let Some(p) = procs.first() {
            println!("  Approach: {} ({} legs)", p.id, p.legs.len());
        }
    }
    Ok(())
}

pub fn handle_metar(icao: &str, weather_name: &str, atis_mode: bool) -> Result<(), String> {
    let ap = get_airport_by_icao(icao).map_err(|e| e.to_string())?;
    let preset = crate::cmd_flight::parse_weather_preset(weather_name)?;
    let wx = wd_scenery::WeatherCondition::from_presets(
        preset,
        TimeOfDayPreset::Morning,
        ap.primary_runway().end_a.heading_true_deg,
    );
    let metar = MetarReport::from_weather(&ap, &wx);
    let _parsed = MetarReport::parse(&metar.raw_text).map_err(|e| e.to_string())?;
    let freqs = radio_frequencies_for_airport(&ap.icao);
    println!("METAR: {}", metar.raw_text);
    if atis_mode {
        let atis = AtisBroadcast::generate(&ap, &wx, 0, &[]);
        println!("ATIS ({:.2} MHz): {}", freqs.atis_mhz, atis.spoken_script);
    }
    Ok(())
}

pub fn handle_atc(icao: &str, callsign: &str, dest_icao: &str) -> Result<(), String> {
    let ap = get_airport_by_icao(icao).map_err(|e| e.to_string())?;
    let wx = wd_scenery::WeatherCondition::from_presets(
        WeatherPreset::ScatteredClouds,
        TimeOfDayPreset::Morning,
        ap.primary_runway().end_a.heading_true_deg,
    );
    let mut mgr = TrafficPatternManager::seed_for_airport(ap.clone());
    mgr.step(5.0);
    let mut atc = AtcController::new(ap.clone(), callsign, "CHARLIE");
    let cl = atc.issue_ifr_clearance(dest_icao, 9000.0, 4215);
    let taxi = atc.request_taxi(&wx);
    let to = atc.request_takeoff_clearance(&wx, &mgr);
    let tcas = evaluate_tcas(DVec3::new(0.0, 0.0, -(ap.elevation_m + 100.0)), DVec3::new(35.0, 0.0, 0.0), &mgr.traffic);

    println!("[{:.2} MHz] {}", cl.frequency_mhz, cl.spoken_text);
    println!("  Readback: {}", cl.pilot_readback);
    println!("[{:.2} MHz] {}", taxi.frequency_mhz, taxi.spoken_text);
    println!("[{:.2} MHz] {}", to.frequency_mhz, to.spoken_text);
    println!("Pattern traffic ({} aircraft) | TCAS: {} ({:.1} nm)", mgr.traffic.len(), tcas.callout_text, tcas.slant_range_nm);
    Ok(())
}

pub fn handle_calibrate(template_name: &str) -> Result<(), String> {
    let tpl = match template_name.to_ascii_lowercase().as_str() {
        "t16000" | "hotas" => HardwarePresetTemplate::ThrustmasterT16000Hotas,
        "honeycomb" => HardwarePresetTemplate::HoneycombYokeQuadrant,
        "gamepad" => HardwarePresetTemplate::GamepadDualAnalog,
        "heli" | "helicopter" => HardwarePresetTemplate::HelicopterCyclicPedalRig,
        _ => HardwarePresetTemplate::KeyboardMousePrecision,
    };
    let mut prof = tpl.build_profile();
    prof.validate().map_err(|e| e.to_string())?;
    let mut wiz = CalibrationWizard::new();
    for v in [-0.98, -0.45, 0.0, 0.45, 0.98] {
        wiz.push_sweep_sample(ControlAxis::Roll, true, v).map_err(|e| e.to_string())?;
    }
    for c in [-0.01, 0.0, 0.01] {
        wiz.push_center_sample(ControlAxis::Roll, true, c).map_err(|e| e.to_string())?;
    }
    let rep = wiz.finalize(&mut prof).map_err(|e| e.to_string())?;
    let diag = diagnose_axis_curve(ControlAxis::Roll, &prof.axes[&ControlAxis::Roll]);
    println!(
        "Calibration preset '{}' verified: passed={} monotonic={} zero_center={}",
        tpl.display_name(),
        rep.passed,
        diag.monotonic_non_decreasing,
        diag.center_deadzone_zero
    );
    let _ = ControlBindingProfile::default_hotas();
    Ok(())
}

pub fn handle_provenance(json_out: bool) -> Result<(), String> {
    let manifest = ProvenanceManifest::build_shipped()?;
    manifest.verify()?;
    if json_out {
        println!("{}", serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())?);
    } else {
        println!(
            "Provenance Manifest ({} assets, all_permissive={}, sha256={}):",
            manifest.total_entries, manifest.all_licenses_permissive, &manifest.manifest_sha256[..16]
        );
        for e in &manifest.entries {
            println!("  {:<36} {:<30} {:<24} {}", e.asset_id, e.category, e.license, &e.content_sha256[..12]);
        }
    }
    Ok(())
}

pub fn handle_hardware_profile(json_out: bool) -> Result<(), String> {
    let profiles = HardwareSpecRecommendation::published_profiles();
    if json_out {
        println!("{}", serde_json::to_string_pretty(&profiles).map_err(|e| e.to_string())?);
    } else {
        for p in profiles {
            println!(
                "{:?}: {} fps target @ {}x{} | Shadow {}px | {} cached tiles | RAM {}GB | GPU: {}",
                p.tier,
                p.target_fps,
                p.resolution[0],
                p.resolution[1],
                p.shadow_map_size,
                p.max_cached_tiles,
                p.min_ram_gb,
                p.recommended_gpu
            );
        }
    }
    let _ = all_navaids();
    let _ = HoldingPatternSpec {
        fix_ident: "PAE".into(),
        fix_position: all_navaids()[0].position,
        inbound_course_deg: 360.0,
        leg_time_min: 1.0,
        turn_direction: HoldTurnDirection::RightStandard,
        altitude_ft: 5000.0,
    };
    let _ = compute_dme_arc_steer_deg(all_navaids()[0].position, all_navaids()[0].position, 10.0, true);
    Ok(())
}
