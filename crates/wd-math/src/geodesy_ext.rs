//! Orthodrome, rhumb-line geodesic routing, solar ephemeris angles, and Catmull-Rom 3D smoothing.

use crate::{DVec3, GeoPoint, DEG_TO_RAD, M_TO_NM, RAD_TO_DEG};

const EARTH_MEAN_RADIUS_M: f64 = 6_371_000.0;

/// Samples intermediate great-circle waypoints (`count` interior + endpoints) between `a` and `b`.
pub fn interpolate_great_circle(a: GeoPoint, b: GeoPoint, segments: usize) -> Vec<GeoPoint> {
    let n = segments.max(1);
    let lat1 = a.lat_deg * DEG_TO_RAD;
    let lon1 = a.lon_deg * DEG_TO_RAD;
    let lat2 = b.lat_deg * DEG_TO_RAD;
    let lon2 = b.lon_deg * DEG_TO_RAD;

    let d_sin_half = ((lat2 - lat1) * 0.5).sin().powi(2)
        + lat1.cos() * lat2.cos() * ((lon2 - lon1) * 0.5).sin().powi(2);
    let delta = 2.0 * d_sin_half.sqrt().clamp(0.0, 1.0).asin();

    let mut out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let f = i as f64 / n as f64;
        if delta < 1e-8 {
            let lat = a.lat_deg * (1.0 - f) + b.lat_deg * f;
            let lon = a.lon_deg * (1.0 - f) + b.lon_deg * f;
            let alt = a.alt_m * (1.0 - f) + b.alt_m * f;
            if let Ok(pt) = GeoPoint::new(lat, lon, alt) {
                out.push(pt);
            }
            continue;
        }
        let sd = delta.sin();
        let wa = ((1.0 - f) * delta).sin() / sd;
        let wb = (f * delta).sin() / sd;
        let x = wa * lat1.cos() * lon1.cos() + wb * lat2.cos() * lon2.cos();
        let y = wa * lat1.cos() * lon1.sin() + wb * lat2.cos() * lon2.sin();
        let z = wa * lat1.sin() + wb * lat2.sin();
        let lat = z.atan2(x.hypot(y)) * RAD_TO_DEG;
        let lon = y.atan2(x) * RAD_TO_DEG;
        let alt = a.alt_m * (1.0 - f) + b.alt_m * f;
        if let Ok(pt) = GeoPoint::new(lat, lon, alt) {
            out.push(pt);
        }
    }
    out
}

/// Computes rhumb-line (loxodrome) true heading and distance in nautical miles.
pub fn rhumb_heading_and_nm(from: GeoPoint, to: GeoPoint) -> (f64, f64) {
    let lat1 = from.lat_deg * DEG_TO_RAD;
    let lat2 = to.lat_deg * DEG_TO_RAD;
    let dlat = lat2 - lat1;
    let mut dlon = (to.lon_deg - from.lon_deg) * DEG_TO_RAD;
    if dlon.abs() > std::f64::consts::PI {
        dlon = if dlon > 0.0 {
            -(std::f64::consts::TAU - dlon)
        } else {
            std::f64::consts::TAU + dlon
        };
    }

    let dphi = (((lat2 * 0.5) + std::f64::consts::FRAC_PI_4).tan()
        / ((lat1 * 0.5) + std::f64::consts::FRAC_PI_4).tan())
    .ln();
    let q = if dphi.abs() > 1e-10 {
        dlat / dphi
    } else {
        lat1.cos()
    };
    let dist_m = (dlat * dlat + q * q * dlon * dlon).sqrt() * EARTH_MEAN_RADIUS_M;
    let hdg_deg = (dlon.atan2(dphi) * RAD_TO_DEG).rem_euclid(360.0);
    (hdg_deg, dist_m * M_TO_NM)
}

/// Computes astronomical solar elevation and azimuth (deg) from latitude, day-of-year, and solar hour.
pub fn solar_ephemeris_deg(lat_deg: f64, day_of_year: u32, local_solar_hour: f64) -> (f64, f64) {
    let decl_deg = 23.44 * ((360.0 / 365.0) * (day_of_year as f64 - 81.0)).to_radians().sin();
    let lat_r = lat_deg.to_radians();
    let dec_r = decl_deg.to_radians();
    let ha_deg = (local_solar_hour - 12.0) * 15.0;
    let ha_r = ha_deg.to_radians();

    let sin_elev = (lat_r.sin() * dec_r.sin() + lat_r.cos() * dec_r.cos() * ha_r.cos()).clamp(-1.0, 1.0);
    let elev_deg = sin_elev.asin() * RAD_TO_DEG;

    let az_cos = ((dec_r.sin() - lat_r.sin() * sin_elev)
        / (lat_r.cos() * elev_deg.to_radians().cos().max(1e-5)))
    .clamp(-1.0, 1.0);
    let az_raw = az_cos.acos() * RAD_TO_DEG;
    let az_deg = if ha_deg > 0.0 { 360.0 - az_raw } else { az_raw };
    (elev_deg, az_deg)
}

/// Evaluates centripetal Catmull-Rom 3D vector spline across control points `p0..p3` at `t in [0, 1]`.
pub fn catmull_rom_vec3(p0: DVec3, p1: DVec3, p2: DVec3, p3: DVec3, t: f64) -> DVec3 {
    let u = t.clamp(0.0, 1.0);
    let u2 = u * u;
    let u3 = u2 * u;
    let term0 = p1 * 2.0;
    let term1 = (p2 - p0) * u;
    let term2 = (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * u2;
    let term3 = (p1 * 3.0 - p0 - p2 * 3.0 + p3) * u3;
    (term0 + term1 + term2 + term3) * 0.5
}
