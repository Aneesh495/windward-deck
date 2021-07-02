//! Spatial weather hazards: axisymmetric microburst outflow, wake vortices, and mountain rotors.

use serde::{Deserialize, Serialize};
use wd_math::DVec3;

/// Oseguera-Bowles style analytical microburst cell anchored in NED coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MicroburstCell {
    pub center_north_m: f64,
    pub center_east_m: f64,
    pub core_radius_m: f64,
    pub max_outflow_mps: f64,
    pub max_downdraft_mps: f64,
    pub ceiling_agl_m: f64,
}

impl MicroburstCell {
    /// Evaluates induced 3D airmass velocity vector (NED m/s) at an aircraft position and AGL height.
    pub fn sample_wind_ned(&self, pos_ned: DVec3, agl_m: f64) -> DVec3 {
        if agl_m > self.ceiling_agl_m || self.core_radius_m <= 10.0 {
            return DVec3::ZERO;
        }
        let dn = pos_ned.x - self.center_north_m;
        let de = pos_ned.y - self.center_east_m;
        let r = dn.hypot(de);
        let r_norm = r / self.core_radius_m;
        if r_norm > 4.2 {
            return DVec3::ZERO;
        }

        // Radial outflow bell peaking around r = 1.0 * core_radius near the surface
        let height_atten = (1.0 - agl_m / self.ceiling_agl_m).clamp(0.0, 1.0);
        let surface_outflow_weight = (1.0 - (agl_m / 240.0).clamp(0.0, 1.0)).powf(0.7) * height_atten;
        let radial_mag = self.max_outflow_mps * 1.65 * r_norm * (-0.5 * r_norm * r_norm).exp() * surface_outflow_weight;

        // Core downdraft peaking inside r < core_radius at mid-elevation
        let core_weight = (-r_norm * r_norm).exp();
        let downdraft_h_factor = (agl_m / 90.0).clamp(0.0, 1.0) * (1.0 - (agl_m / self.ceiling_agl_m)).clamp(0.0, 1.0);
        let vz_down = self.max_downdraft_mps * core_weight * downdraft_h_factor;

        let (un, ue) = if r > 1.0 { (dn / r, de / r) } else { (0.0, 0.0) };
        DVec3::new(un * radial_mag, ue * radial_mag, vz_down)
    }
}

/// Persistent trailing wake vortex segment behind a heavy preceding departure.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WakeVortexTube {
    pub origin_ned_m: DVec3,
    pub axis_unit_ned: DVec3,
    pub length_m: f64,
    pub circulation_m2ps: f64,
    pub span_m: f64,
}

impl WakeVortexTube {
    pub fn sample_induced_vel_and_roll(
        &self,
        pos_ned: DVec3,
        own_wingspan_m: f64,
    ) -> (DVec3, f64) {
        let rel = pos_ned - self.origin_ned_m;
        let along = rel.dot(self.axis_unit_ned);
        if along < 0.0 || along > self.length_m {
            return (DVec3::ZERO, 0.0);
        }
        let closest = self.axis_unit_ned * along;
        let perp = rel - closest;
        let dist = perp.length().max(4.0);
        if dist > 260.0 {
            return (DVec3::ZERO, 0.0);
        }
        // Hallock-Burnham core tangential swirl v_theta = Gamma / (2*pi*r) * r^2/(r^2+rc^2)
        let rc = (self.span_m * 0.06).max(2.5);
        let v_theta = (self.circulation_m2ps / (std::f64::consts::TAU * dist))
            * ((dist * dist) / (dist * dist + rc * rc));
        let tangent = self.axis_unit_ned.cross(perp).normalized();
        let roll_moment_proxy = (v_theta / (own_wingspan_m.max(6.0))) * 0.25;
        (tangent * v_theta, roll_moment_proxy)
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct WeatherHazardField {
    pub microbursts: Vec<MicroburstCell>,
    pub wake_tubes: Vec<WakeVortexTube>,
    pub visible_moisture: bool,
}

impl WeatherHazardField {
    pub fn sample_wind_delta(
        &self,
        pos_ned: DVec3,
        agl_m: f64,
        own_wingspan_m: f64,
    ) -> (DVec3, DVec3) {
        let mut dv = DVec3::ZERO;
        let mut roll_omega = 0.0;
        for mb in &self.microbursts {
            dv += mb.sample_wind_ned(pos_ned, agl_m);
        }
        for wt in &self.wake_tubes {
            let (wv, r) = wt.sample_induced_vel_and_roll(pos_ned, own_wingspan_m);
            dv += wv;
            roll_omega += r;
        }
        (dv, DVec3::new(roll_omega, 0.0, 0.0))
    }
}
