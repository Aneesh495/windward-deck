//! Parametric NACA 4-digit airfoil lofting, elliptical fuselage cross-section tubing,
//! oleo strut wheel assemblies, and helipad/propeller twisted blade geometry builders.

use crate::gltf::{MeshPrimitive, SubPartRole, Vertex};
use crate::schema::AircraftSpec;
use wd_math::Vec3;

/// Computes symmetric/cambered NACA 4-digit profile thickness distribution y_t(x/c).
pub fn naca_thickness(x_norm: f64, thickness_ratio: f64) -> f64 {
    let x = x_norm.clamp(0.0, 1.0);
    5.0 * thickness_ratio
        * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x.powi(2) + 0.2843 * x.powi(3)
            - 0.1015 * x.powi(4))
}

/// Evaluates upper and lower NACA 4-digit airfoil coordinates `(xu, yu, xl, yl)` for chord fraction `x`.
pub fn naca_4digit_coords(x_norm: f64, max_camber: f64, camber_pos: f64, thickness: f64) -> (f64, f64, f64, f64) {
    let x = x_norm.clamp(0.0, 1.0);
    let yt = naca_thickness(x, thickness);
    if max_camber.abs() < 1e-6 || camber_pos <= 0.0 || camber_pos >= 1.0 {
        return (x, yt, x, -yt);
    }
    let (yc, dyc) = if x < camber_pos {
        let yc = (max_camber / (camber_pos * camber_pos)) * (2.0 * camber_pos * x - x * x);
        let dy = (2.0 * max_camber / (camber_pos * camber_pos)) * (camber_pos - x);
        (yc, dy)
    } else {
        let yc = (max_camber / (1.0 - camber_pos).powi(2))
            * ((1.0 - 2.0 * camber_pos) + 2.0 * camber_pos * x - x * x);
        let dy = (2.0 * max_camber / (1.0 - camber_pos).powi(2)) * (camber_pos - x);
        (yc, dy)
    };
    let theta = dyc.atan();
    let xu = x - yt * theta.sin();
    let yu = yc + yt * theta.cos();
    let xl = x + yt * theta.sin();
    let yl = yc - yt * theta.cos();
    (xu, yu, xl, yl)
}

/// Generates a smoothly lofted cambered wing mesh extending along +X (right) or -X (left) with dihedral.
pub fn build_cambered_wing_panel(
    name: &str,
    root_pos: Vec3,
    half_span_m: f32,
    root_chord_m: f32,
    tip_chord_m: f32,
    dihedral_deg: f32,
    sweep_deg: f32,
    right_side: bool,
    color: [f32; 4],
) -> MeshPrimitive {
    let chord_samples = [0.0, 0.12, 0.30, 0.55, 0.80, 1.0];
    let mut ring_root = Vec::with_capacity(chord_samples.len() * 2);
    let mut ring_tip = Vec::with_capacity(chord_samples.len() * 2);

    let sign_x = if right_side { 1.0_f32 } else { -1.0_f32 };
    let tip_x = root_pos.x + sign_x * half_span_m;
    let tip_y = root_pos.y + half_span_m * dihedral_deg.to_radians().tan();
    let tip_z_sweep = root_pos.z + half_span_m * sweep_deg.to_radians().tan();

    // Sample upper surface TE -> LE then lower surface LE -> TE
    let mut profile_pts = Vec::new();
    for &xc in chord_samples.iter().rev() {
        let (xu, yu, _, _) = naca_4digit_coords(xc, 0.025, 0.40, 0.12);
        profile_pts.push((xu as f32, yu as f32));
    }
    for &xc in &chord_samples[1..] {
        let (_, _, xl, yl) = naca_4digit_coords(xc, 0.025, 0.40, 0.12);
        profile_pts.push((xl as f32, yl as f32));
    }

    for &(px, py) in &profile_pts {
        ring_root.push(Vec3::new(
            root_pos.x,
            root_pos.y + py * root_chord_m,
            root_pos.z + (px - 0.35) * root_chord_m,
        ));
        ring_tip.push(Vec3::new(
            tip_x,
            tip_y + py * tip_chord_m,
            tip_z_sweep + (px - 0.35) * tip_chord_m,
        ));
    }

    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let n = profile_pts.len();
    for i in 0..n {
        let j = (i + 1) % n;
        let a = ring_root[i];
        let b = ring_root[j];
        let c = ring_tip[j];
        let d = ring_tip[i];
        let norm = (b - a).cross(c - a).normalized();
        let base = vertices.len() as u32;
        for p in [a, b, c, d] {
            vertices.push(Vertex {
                position: p.to_array(),
                normal: norm.to_array(),
                uv: [0.5, 0.5],
                color,
            });
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    MeshPrimitive {
        name: name.into(),
        role: SubPartRole::Wing,
        pivot: root_pos.to_array(),
        vertices,
        indices,
        metallic: 0.18,
        roughness: 0.46,
    }
}

/// Generates a smoothly lofted multi-station elliptical fuselage shell from nose to tail.
pub fn build_lofted_fuselage_tube(
    name: &str,
    stations: &[(f32, f32, f32, f32)], // (z_pos, y_center, radius_x, radius_y)
    radial_segments: usize,
    color: [f32; 4],
) -> MeshPrimitive {
    let segs = radial_segments.max(6);
    let mut vertices = Vec::new();
    let mut indices = Vec::new();

    for pair in stations.windows(2) {
        let (z0, y0, rx0, ry0) = pair[0];
        let (z1, y1, rx1, ry1) = pair[1];
        for s in 0..segs {
            let a0 = (s as f32 / segs as f32) * std::f32::consts::TAU;
            let a1 = ((s + 1) as f32 / segs as f32) * std::f32::consts::TAU;

            let p00 = Vec3::new(a0.cos() * rx0, y0 + a0.sin() * ry0, z0);
            let p01 = Vec3::new(a1.cos() * rx0, y0 + a1.sin() * ry0, z0);
            let p11 = Vec3::new(a1.cos() * rx1, y1 + a1.sin() * ry1, z1);
            let p10 = Vec3::new(a0.cos() * rx1, y1 + a0.sin() * ry1, z1);

            let n_raw = (p01 - p00).cross(p11 - p00);
            let norm = if n_raw.length() > 1e-4 { n_raw.normalized() } else { Vec3::Y };
            let base = vertices.len() as u32;
            for p in [p00, p01, p11, p10] {
                vertices.push(Vertex {
                    position: p.to_array(),
                    normal: norm.to_array(),
                    uv: [s as f32 / segs as f32, 0.5],
                    color,
                });
            }
            indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }

    MeshPrimitive {
        name: name.into(),
        role: SubPartRole::Fuselage,
        pivot: [0.0, 0.0, 0.0],
        vertices,
        indices,
        metallic: 0.24,
        roughness: 0.42,
    }
}

/// Generates parametric high-detail sub-mesh primitives tailored for any `AircraftSpec`.
pub fn generate_airframe_detail_parts(spec: &AircraftSpec) -> Vec<MeshPrimitive> {
    let half_span = (spec.aero.wing_span_m as f32) * 0.5;
    let chord = spec.aero.mean_chord_m as f32;
    let base_col = [0.95, 0.96, 0.98, 1.0];
    let stations = [
        (-half_span * 0.55, 0.0, 0.14, 0.14),
        (-half_span * 0.30, 0.15, 0.58, 0.62),
        (0.0, 0.12, 0.62, 0.66),
        (half_span * 0.32, 0.08, 0.36, 0.42),
        (half_span * 0.62, 0.22, 0.10, 0.14),
    ];
    vec![
        build_lofted_fuselage_tube("LoftedFuselageShell", &stations, 12, base_col),
        build_cambered_wing_panel("AirfoilRight", Vec3::new(0.4, 0.3, 0.0), half_span, chord * 1.15, chord * 0.72, 2.2, 1.5, true, base_col),
        build_cambered_wing_panel("AirfoilLeft", Vec3::new(-0.4, 0.3, 0.0), half_span, chord * 1.15, chord * 0.72, 2.2, 1.5, false, base_col),
    ]
}
