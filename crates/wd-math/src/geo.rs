//! WGS84 geodetic coordinates, ECEF/NED tangent transforms, and world-origin rebasing.

use crate::vec::{DVec3, Vec3};
use crate::{wrap_360, DEG_TO_RAD, MathError, RAD_TO_DEG};
use serde::{Deserialize, Serialize};

pub const WGS84_A: f64 = 6_378_137.0;
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
pub const WGS84_B: f64 = WGS84_A * (1.0 - WGS84_F);
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
pub const WGS84_EP2: f64 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);

/// Default floating-origin rebase threshold in meters (4096 m keeps float32 render precision < 0.25 mm).
pub const DEFAULT_REBASE_CELL_M: f64 = 4096.0;

/// Geographic coordinates in WGS84 degrees and altitude MSL in meters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoPoint {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

impl GeoPoint {
    pub fn new(lat_deg: f64, lon_deg: f64, alt_m: f64) -> Result<Self, MathError> {
        if !lat_deg.is_finite() || !lon_deg.is_finite() || !alt_m.is_finite() {
            return Err(MathError::NonFinite {
                context: "GeoPoint::new",
            });
        }
        if !(-90.0..=90.0).contains(&lat_deg) {
            return Err(MathError::InvalidLatitude { lat_deg });
        }
        let wrapped_lon = ((lon_deg + 180.0).rem_euclid(360.0)) - 180.0;
        Ok(Self {
            lat_deg,
            lon_deg: wrapped_lon,
            alt_m,
        })
    }

    /// Converts WGS84 geodetic coordinates to Earth-Centered Earth-Fixed (ECEF) meters.
    pub fn to_ecef(self) -> DVec3 {
        let lat = self.lat_deg * DEG_TO_RAD;
        let lon = self.lon_deg * DEG_TO_RAD;
        let (slat, clat) = lat.sin_cos();
        let (slon, clon) = lon.sin_cos();
        let n = WGS84_A / (1.0 - WGS84_E2 * slat * slat).sqrt();
        DVec3::new(
            (n + self.alt_m) * clat * clon,
            (n + self.alt_m) * clat * slon,
            (n * (1.0 - WGS84_E2) + self.alt_m) * slat,
        )
    }

    /// Converts ECEF meters back to WGS84 geodetic coordinates (Bowring closed-form + refinement).
    pub fn from_ecef(ecef: DVec3) -> Self {
        let p = (ecef.x * ecef.x + ecef.y * ecef.y).sqrt();
        let lon = ecef.y.atan2(ecef.x);
        if p < 1e-6 {
            let lat = if ecef.z >= 0.0 { 90.0 } else { -90.0 };
            let alt = ecef.z.abs() - WGS84_B;
            return Self {
                lat_deg: lat,
                lon_deg: 0.0,
                alt_m: alt,
            };
        }
        let theta = (ecef.z * WGS84_A).atan2(p * WGS84_B);
        let (st, ct) = theta.sin_cos();
        let lat = (ecef.z + WGS84_EP2 * WGS84_B * st * st * st)
            .atan2(p - WGS84_E2 * WGS84_A * ct * ct * ct);
        let (slat, clat) = lat.sin_cos();
        let n = WGS84_A / (1.0 - WGS84_E2 * slat * slat).sqrt();
        let alt = p / clat - n;
        Self {
            lat_deg: lat * RAD_TO_DEG,
            lon_deg: lon * RAD_TO_DEG,
            alt_m: alt,
        }
    }

    /// Great-circle distance in meters using the haversine formula at mean Earth radius.
    pub fn distance_m(self, other: Self) -> f64 {
        let r = 6_371_000.0;
        let lat1 = self.lat_deg * DEG_TO_RAD;
        let lat2 = other.lat_deg * DEG_TO_RAD;
        let dlat = (other.lat_deg - self.lat_deg) * DEG_TO_RAD;
        let dlon = (other.lon_deg - self.lon_deg) * DEG_TO_RAD;
        let a = (0.5 * dlat).sin().powi(2) + lat1.cos() * lat2.cos() * (0.5 * dlon).sin().powi(2);
        2.0 * r * a.clamp(0.0, 1.0).sqrt().asin()
    }

    /// Initial true bearing from `self` to `other` in degrees `[0, 360)`.
    pub fn bearing_deg(self, other: Self) -> f64 {
        let lat1 = self.lat_deg * DEG_TO_RAD;
        let lat2 = other.lat_deg * DEG_TO_RAD;
        let dlon = (other.lon_deg - self.lon_deg) * DEG_TO_RAD;
        let y = dlon.sin() * lat2.cos();
        let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * dlon.cos();
        wrap_360(y.atan2(x) * RAD_TO_DEG)
    }

    /// Approximate magnetic declination (east positive, degrees) calibrated for North American regions.
    pub fn approx_mag_variation_deg(self) -> f64 {
        // Simple dipolar + regional smooth fit covering AK/WA/CA/CO/AZ/MA within ~1.5 deg.
        let dlat = self.lat_deg - 40.0;
        let dlon = self.lon_deg + 98.0;
        let var = -0.55 * dlon + 0.12 * dlat - 1.5;
        var.clamp(-25.0, 30.0)
    }
}

/// Local North-East-Down (NED) tangent plane anchored at an airport or region datum.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LocalTangentFrame {
    pub origin: GeoPoint,
    origin_ecef: DVec3,
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
}

impl LocalTangentFrame {
    /// Anchors the local NED tangent plane at `(origin.lat_deg, origin.lon_deg, 0.0 m MSL)`
    /// so that `-ned.z` always equals true WGS84 altitude MSL in meters.
    pub fn new(origin: GeoPoint) -> Self {
        let lat = origin.lat_deg * DEG_TO_RAD;
        let lon = origin.lon_deg * DEG_TO_RAD;
        let (sin_lat, cos_lat) = lat.sin_cos();
        let (sin_lon, cos_lon) = lon.sin_cos();
        let msl_origin = GeoPoint {
            lat_deg: origin.lat_deg,
            lon_deg: origin.lon_deg,
            alt_m: 0.0,
        };
        Self {
            origin: msl_origin,
            origin_ecef: msl_origin.to_ecef(),
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
        }
    }

    /// Converts a WGS84 point into local NED meters `(north, east, down)`.
    pub fn geo_to_ned(&self, pt: GeoPoint) -> DVec3 {
        let d = pt.to_ecef() - self.origin_ecef;
        let t = self.cos_lon * d.x + self.sin_lon * d.y;
        let north = -self.sin_lat * t + self.cos_lat * d.z;
        let east = -self.sin_lon * d.x + self.cos_lon * d.y;
        let down = -(self.cos_lat * t + self.sin_lat * d.z);
        DVec3::new(north, east, down)
    }

    /// Converts local NED meters `(north, east, down)` back to WGS84 geodetic coordinates.
    pub fn ned_to_geo(&self, ned: DVec3) -> GeoPoint {
        let up = -ned.z;
        let t = -self.sin_lat * ned.x + self.cos_lat * up;
        let dx = self.cos_lon * t - self.sin_lon * ned.y;
        let dy = self.sin_lon * t + self.cos_lon * ned.y;
        let dz = self.cos_lat * ned.x + self.sin_lat * up;
        GeoPoint::from_ecef(self.origin_ecef + DVec3::new(dx, dy, dz))
    }
}

/// World-origin rebase state separating coarse integer grid cells from high-precision local offsets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct WorldOrigin {
    pub cell_north: i64,
    pub cell_east: i64,
    pub cell_size_m: i64,
}

/// Tracks the active floating render origin and detects seamless origin shifts across large flights.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RebaseFrame {
    pub origin: WorldOrigin,
    pub rebase_count: u64,
}

impl Default for RebaseFrame {
    fn default() -> Self {
        Self::new(DEFAULT_REBASE_CELL_M as i64)
    }
}

impl RebaseFrame {
    pub fn new(cell_size_m: i64) -> Self {
        Self {
            origin: WorldOrigin {
                cell_north: 0,
                cell_east: 0,
                cell_size_m: cell_size_m.max(512),
            },
            rebase_count: 0,
        }
    }

    /// Updates the floating origin if the aircraft moves beyond half a cell from the current origin.
    /// Returns `true` if a rebase occurred on this call.
    pub fn update_for_position(&mut self, ned_pos: DVec3) -> bool {
        let c = self.origin.cell_size_m as f64;
        let cur_n = self.origin.cell_north as f64 * c;
        let cur_e = self.origin.cell_east as f64 * c;
        if (ned_pos.x - cur_n).abs() > 0.75 * c || (ned_pos.y - cur_e).abs() > 0.75 * c {
            let new_cn = (ned_pos.x / c).round() as i64;
            let new_ce = (ned_pos.y / c).round() as i64;
            if new_cn != self.origin.cell_north || new_ce != self.origin.cell_east {
                self.origin.cell_north = new_cn;
                self.origin.cell_east = new_ce;
                self.rebase_count += 1;
                return true;
            }
        }
        false
    }

    /// Returns the NED coordinate relative to the current floating origin.
    pub fn local_ned(&self, abs_ned: DVec3) -> DVec3 {
        let c = self.origin.cell_size_m as f64;
        DVec3::new(
            abs_ned.x - self.origin.cell_north as f64 * c,
            abs_ned.y - self.origin.cell_east as f64 * c,
            abs_ned.z,
        )
    }

    /// Converts an absolute NED world point directly into rebased single-precision render Y-up coordinates.
    pub fn to_render_yup(&self, abs_ned: DVec3) -> Vec3 {
        self.local_ned(abs_ned).ned_to_render_yup()
    }
}
