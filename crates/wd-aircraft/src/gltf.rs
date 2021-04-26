//! Procedural Khronos glTF 2.0 aircraft 3D model generator, serializer, and validator.

use crate::schema::{AircraftError, AircraftFamily, AircraftSpec};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use wd_math::Vec3;

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
    pub color: [f32; 4],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SubPartRole {
    Fuselage,
    Wing,
    Tail,
    AileronLeft,
    AileronRight,
    Elevator,
    Rudder,
    Flap,
    LandingGear,
    PropellerOrMainRotor,
    TailRotor,
    CanopyGlass,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshPrimitive {
    pub name: String,
    pub role: SubPartRole,
    pub pivot: [f32; 3],
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub metallic: f32,
    pub roughness: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshPart {
    pub name: String,
    pub primitive: MeshPrimitive,
}

/// Complete 3D aircraft model ready for GPU/software rendering and glTF 2.0 export.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GltfAsset {
    pub aircraft_id: String,
    pub parts: Vec<MeshPart>,
    pub bounding_radius_m: f32,
    pub gltf_sha256: String,
}

/// Minimal Khronos glTF 2.0 JSON container with embedded data URI buffer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GltfDocument {
    pub asset: GltfAssetHeader,
    pub scene: usize,
    pub scenes: Vec<GltfScene>,
    pub nodes: Vec<GltfNode>,
    pub meshes: Vec<GltfMesh>,
    pub materials: Vec<GltfMaterial>,
    pub accessors: Vec<GltfAccessor>,
    pub buffer_views: Vec<GltfBufferView>,
    pub buffers: Vec<GltfBuffer>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GltfAssetHeader {
    pub version: String,
    pub generator: String,
    pub copyright: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GltfScene {
    pub name: String,
    pub nodes: Vec<usize>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GltfNode {
    pub name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub translation: Option<[f32; 3]>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GltfMesh {
    pub name: String,
    pub primitives: Vec<GltfMeshPrimitive>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GltfMeshPrimitive {
    pub attributes: GltfAttributes,
    pub indices: usize,
    pub material: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub struct GltfAttributes {
    pub position: usize,
    pub normal: usize,
    pub texcoord_0: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GltfMaterial {
    pub name: String,
    pub pbr_metallic_roughness: GltfPbrMetallicRoughness,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GltfPbrMetallicRoughness {
    pub base_color_factor: [f32; 4],
    pub metallic_factor: f32,
    pub roughness_factor: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GltfAccessor {
    pub buffer_view: usize,
    pub component_type: u32,
    pub count: usize,
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min: Option<[f32; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max: Option<[f32; 3]>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GltfBufferView {
    pub buffer: usize,
    pub byte_offset: usize,
    pub byte_length: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GltfBuffer {
    pub byte_length: usize,
    pub uri: String,
}

impl GltfAsset {
    /// Generates an original 3D mesh hierarchy tailored to the aircraft family and dimensions.
    /// Local aircraft render frame: `+X` = right wing, `+Y` = up, `-Z` = nose forward.
    pub fn generate_for_aircraft(spec: &AircraftSpec) -> Result<Self, AircraftError> {
        spec.validate()?;
        let mut parts = Vec::new();
        let span = spec.aero.wing_span_m as f32;
        let chord = spec.aero.mean_chord_m as f32;

        match spec.family {
            AircraftFamily::Trainer | AircraftFamily::Turboprop => {
                let high_wing_y = if spec.family == AircraftFamily::Trainer { 0.62 } else { 0.84 };
                let fuse_len = if spec.family == AircraftFamily::Trainer { 7.6 } else { 11.4 };
                let fuse_r = if spec.family == AircraftFamily::Trainer { 0.56 } else { 0.78 };
                let primary_color = if spec.family == AircraftFamily::Trainer {
                    [0.92, 0.94, 0.97, 1.0]
                } else {
                    [0.88, 0.90, 0.92, 1.0]
                };
                let accent = if spec.family == AircraftFamily::Trainer {
                    [0.14, 0.38, 0.72, 1.0]
                } else {
                    [0.72, 0.22, 0.14, 1.0]
                };

                parts.push(make_tapered_fuselage(
                    "fuselage",
                    fuse_len,
                    fuse_r,
                    primary_color,
                    accent,
                ));
                parts.push(make_box_part(
                    "canopy_glass",
                    SubPartRole::CanopyGlass,
                    [0.0, 0.28 * fuse_r + 0.18, -0.15 * fuse_len],
                    [0.0, 0.28 * fuse_r + 0.18, -0.15 * fuse_len],
                    [fuse_r * 0.78, fuse_r * 0.42, fuse_len * 0.16],
                    [0.18, 0.34, 0.46, 0.88],
                    0.1,
                    0.12,
                ));
                parts.push(make_wing_part(
                    "main_wing",
                    SubPartRole::Wing,
                    span,
                    chord,
                    0.0,
                    high_wing_y,
                    0.0,
                    0.04,
                    primary_color,
                ));
                parts.push(make_box_part(
                    "aileron_left",
                    SubPartRole::AileronLeft,
                    [-span * 0.36, high_wing_y, chord * 0.46],
                    [-span * 0.36, high_wing_y, chord * 0.35],
                    [span * 0.12, 0.03, chord * 0.15],
                    accent,
                    0.2,
                    0.45,
                ));
                parts.push(make_box_part(
                    "aileron_right",
                    SubPartRole::AileronRight,
                    [span * 0.36, high_wing_y, chord * 0.46],
                    [span * 0.36, high_wing_y, chord * 0.35],
                    [span * 0.12, 0.03, chord * 0.15],
                    accent,
                    0.2,
                    0.45,
                ));
                parts.push(make_box_part(
                    "flaps",
                    SubPartRole::Flap,
                    [0.0, high_wing_y - 0.02, chord * 0.45],
                    [0.0, high_wing_y - 0.02, chord * 0.34],
                    [span * 0.20, 0.03, chord * 0.14],
                    [0.24, 0.26, 0.30, 1.0],
                    0.3,
                    0.5,
                ));
                let tail_z = fuse_len * 0.44;
                parts.push(make_box_part(
                    "h_stabilizer",
                    SubPartRole::Tail,
                    [0.0, 0.12, tail_z],
                    [0.0, 0.12, tail_z],
                    [span * 0.17, 0.035, chord * 0.38],
                    primary_color,
                    0.2,
                    0.4,
                ));
                parts.push(make_box_part(
                    "elevator",
                    SubPartRole::Elevator,
                    [0.0, 0.12, tail_z + chord * 0.40],
                    [0.0, 0.12, tail_z + chord * 0.28],
                    [span * 0.16, 0.025, chord * 0.12],
                    accent,
                    0.2,
                    0.45,
                ));
                parts.push(make_box_part(
                    "v_stabilizer",
                    SubPartRole::Tail,
                    [0.0, fuse_r * 1.15, tail_z - 0.1],
                    [0.0, fuse_r * 1.15, tail_z - 0.1],
                    [0.04, fuse_r * 1.1, chord * 0.44],
                    accent,
                    0.2,
                    0.45,
                ));
                parts.push(make_box_part(
                    "rudder",
                    SubPartRole::Rudder,
                    [0.0, fuse_r * 1.15, tail_z + chord * 0.36],
                    [0.0, fuse_r * 1.15, tail_z + chord * 0.22],
                    [0.03, fuse_r * 1.02, chord * 0.14],
                    primary_color,
                    0.2,
                    0.45,
                ));
                // Tricycle landing gear struts & tires
                parts.push(make_tricycle_gear_mesh(spec));
                // Nose propeller blades
                let prop_r = (spec.propulsion.prop_diameter_m as f32 * 0.5).max(0.8);
                let blades = if spec.family == AircraftFamily::Trainer { 2 } else { 3 };
                parts.push(make_rotor_or_prop_mesh(
                    "propeller",
                    SubPartRole::PropellerOrMainRotor,
                    [0.0, 0.0, -fuse_len * 0.52],
                    prop_r,
                    0.09,
                    blades,
                    true,
                    [0.18, 0.20, 0.22, 1.0],
                ));
            }
            AircraftFamily::Glider => {
                let fuse_len = 7.2_f32;
                let primary = [0.97, 0.98, 0.99, 1.0];
                let tip_accent = [0.90, 0.25, 0.12, 1.0];
                parts.push(make_tapered_fuselage("fuselage", fuse_len, 0.34, primary, tip_accent));
                parts.push(make_box_part(
                    "canopy_glass",
                    SubPartRole::CanopyGlass,
                    [0.0, 0.24, -1.4],
                    [0.0, 0.24, -1.4],
                    [0.24, 0.18, 0.95],
                    [0.16, 0.30, 0.44, 0.85],
                    0.08,
                    0.10,
                ));
                parts.push(make_wing_part(
                    "sailplane_wing",
                    SubPartRole::Wing,
                    span,
                    chord,
                    0.0,
                    0.12,
                    0.05,
                    0.06,
                    primary,
                ));
                parts.push(make_box_part(
                    "aileron_left",
                    SubPartRole::AileronLeft,
                    [-span * 0.38, 0.28, chord * 0.42],
                    [-span * 0.38, 0.28, chord * 0.34],
                    [span * 0.11, 0.02, chord * 0.14],
                    tip_accent,
                    0.1,
                    0.25,
                ));
                parts.push(make_box_part(
                    "aileron_right",
                    SubPartRole::AileronRight,
                    [span * 0.38, 0.28, chord * 0.42],
                    [span * 0.38, 0.28, chord * 0.34],
                    [span * 0.11, 0.02, chord * 0.14],
                    tip_accent,
                    0.1,
                    0.25,
                ));
                // T-tail
                let tz = fuse_len * 0.46;
                parts.push(make_box_part(
                    "v_stabilizer",
                    SubPartRole::Tail,
                    [0.0, 0.65, tz],
                    [0.0, 0.65, tz],
                    [0.03, 0.65, 0.38],
                    primary,
                    0.1,
                    0.25,
                ));
                parts.push(make_box_part(
                    "t_tail_stabilizer",
                    SubPartRole::Tail,
                    [0.0, 1.28, tz + 0.08],
                    [0.0, 1.28, tz + 0.08],
                    [1.35, 0.025, 0.28],
                    primary,
                    0.1,
                    0.25,
                ));
                parts.push(make_box_part(
                    "elevator",
                    SubPartRole::Elevator,
                    [0.0, 1.28, tz + 0.38],
                    [0.0, 1.28, tz + 0.28],
                    [1.30, 0.02, 0.11],
                    tip_accent,
                    0.1,
                    0.25,
                ));
                parts.push(make_box_part(
                    "rudder",
                    SubPartRole::Rudder,
                    [0.0, 0.65, tz + 0.40],
                    [0.0, 0.65, tz + 0.28],
                    [0.025, 0.58, 0.14],
                    tip_accent,
                    0.1,
                    0.25,
                ));
                parts.push(make_box_part(
                    "monowheel",
                    SubPartRole::LandingGear,
                    [0.0, -0.44, -0.15],
                    [0.0, -0.35, -0.15],
                    [0.08, 0.18, 0.22],
                    [0.14, 0.14, 0.16, 1.0],
                    0.2,
                    0.7,
                ));
            }
            AircraftFamily::RegionalJet => {
                let fuse_len = 27.5_f32;
                let fuse_r = 1.48_f32;
                let primary = [0.93, 0.95, 0.97, 1.0];
                let livery = [0.10, 0.26, 0.48, 1.0];
                parts.push(make_tapered_fuselage("fuselage", fuse_len, fuse_r, primary, livery));
                parts.push(make_box_part(
                    "cockpit_glazing",
                    SubPartRole::CanopyGlass,
                    [0.0, 0.62, -fuse_len * 0.39],
                    [0.0, 0.62, -fuse_len * 0.39],
                    [0.95, 0.38, 1.35],
                    [0.14, 0.26, 0.38, 0.92],
                    0.15,
                    0.10,
                ));
                parts.push(make_wing_part(
                    "swept_wing",
                    SubPartRole::Wing,
                    span,
                    chord,
                    3.2,
                    -0.45,
                    0.28,
                    0.04,
                    primary,
                ));
                // Twin underwing turbofan nacelles
                for (name, side) in [("engine_left", -1.0_f32), ("engine_right", 1.0_f32)] {
                    parts.push(make_box_part(
                        name,
                        SubPartRole::Fuselage,
                        [side * 3.85, -1.05, -0.8],
                        [side * 3.85, -1.05, -0.8],
                        [0.72, 0.72, 2.05],
                        livery,
                        0.45,
                        0.32,
                    ));
                }
                parts.push(make_box_part(
                    "aileron_left",
                    SubPartRole::AileronLeft,
                    [-span * 0.39, -0.1, 3.6],
                    [-span * 0.39, -0.1, 3.2],
                    [span * 0.10, 0.05, 0.42],
                    livery,
                    0.25,
                    0.4,
                ));
                parts.push(make_box_part(
                    "aileron_right",
                    SubPartRole::AileronRight,
                    [span * 0.39, -0.1, 3.6],
                    [span * 0.39, -0.1, 3.2],
                    [span * 0.10, 0.05, 0.42],
                    livery,
                    0.25,
                    0.4,
                ));
                parts.push(make_box_part(
                    "flaps",
                    SubPartRole::Flap,
                    [0.0, -0.45, 2.45],
                    [0.0, -0.45, 2.0],
                    [span * 0.22, 0.06, 0.48],
                    [0.32, 0.35, 0.38, 1.0],
                    0.35,
                    0.45,
                ));
                let tz = fuse_len * 0.43;
                parts.push(make_box_part(
                    "h_stabilizer",
                    SubPartRole::Tail,
                    [0.0, 0.45, tz],
                    [0.0, 0.45, tz],
                    [4.8, 0.08, 1.15],
                    primary,
                    0.25,
                    0.4,
                ));
                parts.push(make_box_part(
                    "elevator",
                    SubPartRole::Elevator,
                    [0.0, 0.45, tz + 1.25],
                    [0.0, 0.45, tz + 0.95],
                    [4.5, 0.06, 0.35],
                    livery,
                    0.25,
                    0.4,
                ));
                parts.push(make_box_part(
                    "v_stabilizer",
                    SubPartRole::Tail,
                    [0.0, 2.45, tz - 0.3],
                    [0.0, 2.45, tz - 0.3],
                    [0.10, 2.35, 1.65],
                    livery,
                    0.25,
                    0.4,
                ));
                parts.push(make_box_part(
                    "rudder",
                    SubPartRole::Rudder,
                    [0.0, 2.45, tz + 1.45],
                    [0.0, 2.45, tz + 1.05],
                    [0.08, 2.15, 0.45],
                    primary,
                    0.25,
                    0.4,
                ));
                parts.push(make_tricycle_gear_mesh(spec));
            }
            AircraftFamily::LightRotorcraft | AircraftFamily::UtilityRotorcraft => {
                let is_light = spec.family == AircraftFamily::LightRotorcraft;
                let rotor = spec.rotor.as_ref().unwrap();
                let cabin_len = if is_light { 3.1_f32 } else { 6.2_f32 };
                let cabin_w = if is_light { 0.65_f32 } else { 1.15_f32 };
                let cabin_h = if is_light { 0.72_f32 } else { 1.05_f32 };
                let primary = if is_light {
                    [0.16, 0.44, 0.78, 1.0]
                } else {
                    [0.86, 0.30, 0.14, 1.0] // SAR rescue orange-red
                };
                let trim = [0.94, 0.95, 0.96, 1.0];

                parts.push(make_box_part(
                    "cabin_pod",
                    SubPartRole::Fuselage,
                    [0.0, 0.0, -0.25],
                    [0.0, 0.0, -0.25],
                    [cabin_w, cabin_h, cabin_len * 0.5],
                    primary,
                    0.25,
                    0.35,
                ));
                parts.push(make_box_part(
                    "bubble_canopy",
                    SubPartRole::CanopyGlass,
                    [0.0, 0.1, -cabin_len * 0.45],
                    [0.0, 0.1, -cabin_len * 0.45],
                    [cabin_w * 0.92, cabin_h * 0.78, cabin_len * 0.25],
                    [0.16, 0.34, 0.48, 0.88],
                    0.1,
                    0.1,
                ));
                let boom_len = rotor.tail_rotor_arm_m as f32;
                parts.push(make_box_part(
                    "tail_boom",
                    SubPartRole::Tail,
                    [0.0, 0.18, boom_len * 0.52],
                    [0.0, 0.18, boom_len * 0.52],
                    [cabin_w * 0.24, cabin_h * 0.24, boom_len * 0.48],
                    trim,
                    0.25,
                    0.4,
                ));
                parts.push(make_box_part(
                    "tail_fin",
                    SubPartRole::Rudder,
                    [0.0, 0.42, boom_len * 0.96],
                    [0.0, 0.42, boom_len * 0.96],
                    [0.04, cabin_h * 0.72, 0.35],
                    primary,
                    0.2,
                    0.4,
                ));
                // Twin landing skids
                parts.push(make_skid_gear_mesh(spec));
                // Main rotor assembly at mast_offset_m
                let mast_y = (-rotor.mast_offset_m.z) as f32;
                parts.push(make_rotor_or_prop_mesh(
                    "main_rotor",
                    SubPartRole::PropellerOrMainRotor,
                    [0.0, mast_y, 0.0],
                    rotor.main_rotor_radius_m as f32,
                    rotor.blade_chord_m as f32,
                    rotor.blade_count,
                    false,
                    [0.14, 0.15, 0.17, 1.0],
                ));
                parts.push(make_rotor_or_prop_mesh(
                    "tail_rotor",
                    SubPartRole::TailRotor,
                    [cabin_w * 0.32, 0.46, boom_len],
                    (rotor.main_rotor_radius_m as f32 * 0.18).max(0.55),
                    0.09,
                    2,
                    true,
                    [0.88, 0.86, 0.22, 1.0],
                ));
            }
        }

        let mut max_r2 = 1.0_f32;
        for p in &parts {
            for v in &p.primitive.vertices {
                let r2 = v.position[0] * v.position[0]
                    + v.position[1] * v.position[1]
                    + v.position[2] * v.position[2];
                if r2 > max_r2 {
                    max_r2 = r2;
                }
            }
        }

        let mut asset = Self {
            aircraft_id: spec.id.clone(),
            parts,
            bounding_radius_m: max_r2.sqrt(),
            gltf_sha256: String::new(),
        };
        let doc = asset.to_gltf_document();
        let json = serde_json::to_vec(&doc).map_err(|e| AircraftError::GltfError(e.to_string()))?;
        let digest = Sha256::digest(&json);
        asset.gltf_sha256 = digest.iter().map(|b| format!("{:02x}", b)).collect();
        Ok(asset)
    }

    /// Exports this procedural 3D model as a self-contained Khronos glTF 2.0 document with embedded base64 buffer.
    pub fn to_gltf_document(&self) -> GltfDocument {
        let mut raw_bin: Vec<u8> = Vec::new();
        let mut buffer_views = Vec::new();
        let mut accessors = Vec::new();
        let mut materials = Vec::new();
        let mut meshes = Vec::new();
        let mut nodes = Vec::new();
        let mut root_nodes = Vec::new();

        for (idx, part) in self.parts.iter().enumerate() {
            let prim = &part.primitive;
            // Align buffer offset to 4 bytes
            while raw_bin.len() % 4 != 0 {
                raw_bin.push(0);
            }
            let pos_offset = raw_bin.len();
            let mut min_p = [f32::MAX; 3];
            let mut max_p = [f32::MIN; 3];
            for v in &prim.vertices {
                for k in 0..3 {
                    min_p[k] = min_p[k].min(v.position[k]);
                    max_p[k] = max_p[k].max(v.position[k]);
                    raw_bin.extend_from_slice(&v.position[k].to_le_bytes());
                }
            }
            let pos_len = raw_bin.len() - pos_offset;
            let pos_bv = buffer_views.len();
            buffer_views.push(GltfBufferView {
                buffer: 0,
                byte_offset: pos_offset,
                byte_length: pos_len,
                target: Some(34962),
            });
            let pos_acc = accessors.len();
            accessors.push(GltfAccessor {
                buffer_view: pos_bv,
                component_type: 5126, // FLOAT
                count: prim.vertices.len(),
                kind: "VEC3".into(),
                min: Some(min_p),
                max: Some(max_p),
            });

            let norm_offset = raw_bin.len();
            for v in &prim.vertices {
                for k in 0..3 {
                    raw_bin.extend_from_slice(&v.normal[k].to_le_bytes());
                }
            }
            let norm_len = raw_bin.len() - norm_offset;
            let norm_bv = buffer_views.len();
            buffer_views.push(GltfBufferView {
                buffer: 0,
                byte_offset: norm_offset,
                byte_length: norm_len,
                target: Some(34962),
            });
            let norm_acc = accessors.len();
            accessors.push(GltfAccessor {
                buffer_view: norm_bv,
                component_type: 5126,
                count: prim.vertices.len(),
                kind: "VEC3".into(),
                min: None,
                max: None,
            });

            let uv_offset = raw_bin.len();
            for v in &prim.vertices {
                for k in 0..2 {
                    raw_bin.extend_from_slice(&v.uv[k].to_le_bytes());
                }
            }
            let uv_len = raw_bin.len() - uv_offset;
            let uv_bv = buffer_views.len();
            buffer_views.push(GltfBufferView {
                buffer: 0,
                byte_offset: uv_offset,
                byte_length: uv_len,
                target: Some(34962),
            });
            let uv_acc = accessors.len();
            accessors.push(GltfAccessor {
                buffer_view: uv_bv,
                component_type: 5126,
                count: prim.vertices.len(),
                kind: "VEC2".into(),
                min: None,
                max: None,
            });

            let idx_offset = raw_bin.len();
            for &i in &prim.indices {
                raw_bin.extend_from_slice(&i.to_le_bytes());
            }
            let idx_len = raw_bin.len() - idx_offset;
            let idx_bv = buffer_views.len();
            buffer_views.push(GltfBufferView {
                buffer: 0,
                byte_offset: idx_offset,
                byte_length: idx_len,
                target: Some(34963),
            });
            let idx_acc = accessors.len();
            accessors.push(GltfAccessor {
                buffer_view: idx_bv,
                component_type: 5125, // UNSIGNED_INT
                count: prim.indices.len(),
                kind: "SCALAR".into(),
                min: None,
                max: None,
            });

            let base_color = prim
                .vertices
                .first()
                .map(|v| v.color)
                .unwrap_or([0.8, 0.8, 0.8, 1.0]);
            materials.push(GltfMaterial {
                name: format!("mat_{}", part.name),
                pbr_metallic_roughness: GltfPbrMetallicRoughness {
                    base_color_factor: base_color,
                    metallic_factor: prim.metallic,
                    roughness_factor: prim.roughness,
                },
            });

            meshes.push(GltfMesh {
                name: part.name.clone(),
                primitives: vec![GltfMeshPrimitive {
                    attributes: GltfAttributes {
                        position: pos_acc,
                        normal: norm_acc,
                        texcoord_0: uv_acc,
                    },
                    indices: idx_acc,
                    material: idx,
                }],
            });

            nodes.push(GltfNode {
                name: part.name.clone(),
                mesh: Some(idx),
                translation: None,
            });
            root_nodes.push(idx);
        }

        let b64 = base64_encode(&raw_bin);
        GltfDocument {
            asset: GltfAssetHeader {
                version: "2.0".into(),
                generator: "Windward Deck Procedural glTF Builder 1.0".into(),
                copyright: "MIT License - Windward Deck Originals".into(),
            },
            scene: 0,
            scenes: vec![GltfScene {
                name: self.aircraft_id.clone(),
                nodes: root_nodes,
            }],
            nodes,
            meshes,
            materials,
            accessors,
            buffer_views,
            buffers: vec![GltfBuffer {
                byte_length: raw_bin.len(),
                uri: format!("data:application/octet-stream;base64,{}", b64),
            }],
        }
    }

    pub fn validate_gltf_document(doc: &GltfDocument) -> Result<(), AircraftError> {
        if doc.asset.version != "2.0" {
            return Err(AircraftError::GltfError(format!(
                "unsupported glTF version '{}'",
                doc.asset.version
            )));
        }
        if doc.meshes.is_empty() || doc.buffers.is_empty() {
            return Err(AircraftError::GltfError("glTF document has no meshes or buffers".into()));
        }
        for mesh in &doc.meshes {
            for prim in &mesh.primitives {
                if prim.attributes.position >= doc.accessors.len()
                    || prim.attributes.normal >= doc.accessors.len()
                    || prim.indices >= doc.accessors.len()
                    || prim.material >= doc.materials.len()
                {
                    return Err(AircraftError::GltfError(format!(
                        "mesh '{}' references out-of-range accessor or material",
                        mesh.name
                    )));
                }
            }
        }
        Ok(())
    }
}

fn make_box_part(
    name: &str,
    role: SubPartRole,
    center: [f32; 3],
    pivot: [f32; 3],
    half_extents: [f32; 3],
    color: [f32; 4],
    metallic: f32,
    roughness: f32,
) -> MeshPart {
    let mut vertices = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    append_box(&mut vertices, &mut indices, center, half_extents, color);
    MeshPart {
        name: name.into(),
        primitive: MeshPrimitive {
            name: name.into(),
            role,
            pivot,
            vertices,
            indices,
            metallic,
            roughness,
        },
    }
}

fn make_tapered_fuselage(
    name: &str,
    length: f32,
    radius: f32,
    primary: [f32; 4],
    accent: [f32; 4],
) -> MeshPart {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    // Nose cone, cabin section, aft tail taper
    append_box(
        &mut vertices,
        &mut indices,
        [0.0, 0.0, -length * 0.34],
        [radius * 0.62, radius * 0.65, length * 0.14],
        accent,
    );
    append_box(
        &mut vertices,
        &mut indices,
        [0.0, 0.0, -length * 0.04],
        [radius, radius * 0.92, length * 0.22],
        primary,
    );
    append_box(
        &mut vertices,
        &mut indices,
        [0.0, 0.08 * radius, length * 0.30],
        [radius * 0.44, radius * 0.48, length * 0.20],
        primary,
    );
    MeshPart {
        name: name.into(),
        primitive: MeshPrimitive {
            name: name.into(),
            role: SubPartRole::Fuselage,
            pivot: [0.0, 0.0, 0.0],
            vertices,
            indices,
            metallic: 0.28,
            roughness: 0.38,
        },
    }
}

#[allow(clippy::too_many_arguments)]
fn make_wing_part(
    name: &str,
    role: SubPartRole,
    span: f32,
    chord: f32,
    sweep_z: f32,
    y: f32,
    dihedral_y: f32,
    thickness_ratio: f32,
    color: [f32; 4],
) -> MeshPart {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let half_span = span * 0.5;
    let thick = (chord * thickness_ratio).max(0.05);

    // Build left and right wing panels from root to tip in 2 segments each for sweep/dihedral
    for side in [-1.0_f32, 1.0_f32] {
        for seg in 0..2 {
            let t0 = seg as f32 * 0.5;
            let t1 = (seg + 1) as f32 * 0.5;
            let tm = 0.5 * (t0 + t1);
            let x = side * half_span * tm;
            let cy = y + dihedral_y * half_span * tm;
            let cz = sweep_z * tm;
            let seg_w = half_span * 0.25;
            let seg_c = chord * (1.0 - 0.32 * tm) * 0.5;
            append_box(&mut vertices, &mut indices, [x, cy, cz], [seg_w, thick, seg_c], color);
        }
    }

    MeshPart {
        name: name.into(),
        primitive: MeshPrimitive {
            name: name.into(),
            role,
            pivot: [0.0, y, 0.0],
            vertices,
            indices,
            metallic: 0.22,
            roughness: 0.38,
        },
    }
}

fn make_tricycle_gear_mesh(spec: &AircraftSpec) -> MeshPart {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let tire_col = [0.12, 0.13, 0.15, 1.0];
    let strut_col = [0.68, 0.72, 0.76, 1.0];
    for gp in &spec.gear.points {
        // Convert physics FRD (X fwd, Y right, Z down) to render (+X right, +Y up, -Z fwd)
        let rx = gp.pos_body_m.y as f32;
        let ry = (-gp.pos_body_m.z) as f32;
        let rz = (-gp.pos_body_m.x) as f32;
        append_box(
            &mut vertices,
            &mut indices,
            [rx, ry + 0.24, rz],
            [0.04, 0.24, 0.04],
            strut_col,
        );
        append_box(
            &mut vertices,
            &mut indices,
            [rx, ry + 0.08, rz],
            [0.09, 0.16, 0.16],
            tire_col,
        );
    }
    MeshPart {
        name: "landing_gear".into(),
        primitive: MeshPrimitive {
            name: "landing_gear".into(),
            role: SubPartRole::LandingGear,
            pivot: [0.0, 0.0, 0.0],
            vertices,
            indices,
            metallic: 0.45,
            roughness: 0.65,
        },
    }
}

fn make_skid_gear_mesh(spec: &AircraftSpec) -> MeshPart {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let skid_col = [0.22, 0.24, 0.28, 1.0];
    let half_track = spec
        .gear
        .points
        .iter()
        .map(|p| p.pos_body_m.y.abs() as f32)
        .fold(0.9_f32, f32::max);
    let skid_y = spec
        .gear
        .points
        .iter()
        .map(|p| (-p.pos_body_m.z) as f32)
        .fold(-1.1_f32, f32::min);
    let skid_len = spec
        .gear
        .points
        .iter()
        .map(|p| p.pos_body_m.x.abs() as f32)
        .fold(1.1_f32, f32::max)
        * 1.25;

    for side in [-1.0_f32, 1.0_f32] {
        append_box(
            &mut vertices,
            &mut indices,
            [side * half_track, skid_y + 0.04, 0.0],
            [0.04, 0.04, skid_len],
            skid_col,
        );
        append_box(
            &mut vertices,
            &mut indices,
            [side * half_track * 0.72, skid_y + 0.34, -0.45],
            [0.03, 0.32, 0.03],
            skid_col,
        );
        append_box(
            &mut vertices,
            &mut indices,
            [side * half_track * 0.72, skid_y + 0.34, 0.45],
            [0.03, 0.32, 0.03],
            skid_col,
        );
    }

    MeshPart {
        name: "skid_gear".into(),
        primitive: MeshPrimitive {
            name: "skid_gear".into(),
            role: SubPartRole::LandingGear,
            pivot: [0.0, 0.0, 0.0],
            vertices,
            indices,
            metallic: 0.55,
            roughness: 0.48,
        },
    }
}

#[allow(clippy::too_many_arguments)]
fn make_rotor_or_prop_mesh(
    name: &str,
    role: SubPartRole,
    pivot: [f32; 3],
    radius: f32,
    chord: f32,
    blades: u8,
    vertical_plane: bool,
    color: [f32; 4],
) -> MeshPart {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    // Hub
    append_box(&mut vertices, &mut indices, pivot, [0.10, 0.10, 0.10], [0.28, 0.30, 0.34, 1.0]);
    for i in 0..blades {
        let angle = (i as f32 / blades as f32) * std::f32::consts::TAU;
        let (sa, ca) = angle.sin_cos();
        let half_len = radius * 0.48;
        if vertical_plane {
            let cx = pivot[0] + ca * half_len;
            let cy = pivot[1] + sa * half_len;
            let hx = (ca.abs() * half_len).max(chord * 0.5);
            let hy = (sa.abs() * half_len).max(chord * 0.5);
            append_box(
                &mut vertices,
                &mut indices,
                [cx, cy, pivot[2]],
                [hx, hy, 0.02],
                color,
            );
        } else {
            let cx = pivot[0] + ca * half_len;
            let cz = pivot[2] + sa * half_len;
            let hx = (ca.abs() * half_len).max(chord * 0.5);
            let hz = (sa.abs() * half_len).max(chord * 0.5);
            append_box(
                &mut vertices,
                &mut indices,
                [cx, pivot[1], cz],
                [hx, 0.02, hz],
                color,
            );
        }
    }
    MeshPart {
        name: name.into(),
        primitive: MeshPrimitive {
            name: name.into(),
            role,
            pivot,
            vertices,
            indices,
            metallic: 0.4,
            roughness: 0.35,
        },
    }
}

fn append_box(
    vertices: &mut Vec<Vertex>,
    indices: &mut Vec<u32>,
    c: [f32; 3],
    h: [f32; 3],
    color: [f32; 4],
) {
    let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
        // +X
        ([1.0, 0.0, 0.0], [[h[0], -h[1], h[2]], [h[0], -h[1], -h[2]], [h[0], h[1], -h[2]], [h[0], h[1], h[2]]]),
        // -X
        ([-1.0, 0.0, 0.0], [[-h[0], -h[1], -h[2]], [-h[0], -h[1], h[2]], [-h[0], h[1], h[2]], [-h[0], h[1], -h[2]]]),
        // +Y
        ([0.0, 1.0, 0.0], [[-h[0], h[1], h[2]], [h[0], h[1], h[2]], [h[0], h[1], -h[2]], [-h[0], h[1], -h[2]]]),
        // -Y
        ([0.0, -1.0, 0.0], [[-h[0], -h[1], -h[2]], [h[0], -h[1], -h[2]], [h[0], -h[1], h[2]], [-h[0], -h[1], h[2]]]),
        // +Z
        ([0.0, 0.0, 1.0], [[-h[0], -h[1], h[2]], [h[0], -h[1], h[2]], [h[0], h[1], h[2]], [-h[0], h[1], h[2]]]),
        // -Z
        ([0.0, 0.0, -1.0], [[h[0], -h[1], -h[2]], [-h[0], -h[1], -h[2]], [-h[0], h[1], -h[2]], [h[0], h[1], -h[2]]]),
    ];
    let uvs = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    for (n, corners) in faces {
        let base = vertices.len() as u32;
        for i in 0..4 {
            let p = [c[0] + corners[i][0], c[1] + corners[i][1], c[2] + corners[i][2]];
            let nv = Vec3::new(n[0], n[1], n[2]).normalized();
            vertices.push(Vertex {
                position: p,
                normal: nv.to_array(),
                uv: uvs[i],
                color,
            });
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
}

fn base64_encode(input: &[u8]) -> String {
    const CHARS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as usize;
        let b1 = *chunk.get(1).unwrap_or(&0) as usize;
        let b2 = *chunk.get(2).unwrap_or(&0) as usize;
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(CHARS[(n >> 18) & 0x3F] as char);
        out.push(CHARS[(n >> 12) & 0x3F] as char);
        out.push(if chunk.len() > 1 { CHARS[(n >> 6) & 0x3F] as char } else { '=' });
        out.push(if chunk.len() > 2 { CHARS[n & 0x3F] as char } else { '=' });
    }
    out
}
