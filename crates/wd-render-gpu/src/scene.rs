//! Rebased 3D GPU geometry builder for terrain tiles, runways, PAPI/ALS, OSM blocks, clouds, and aircraft.

use bytemuck::{Pod, Zeroable};
use wd_aircraft::{CockpitPanelSpec, GltfAsset, SubPartRole};
use wd_cockpit::CameraMode;
use wd_math::{Mat4, RebaseFrame, Vec3};
use wd_scenery::{windsock_tip_offset_yup, PapiIndication, PropKind, SceneryWorld, SkyLightingState, TerrainTile};
use wd_sim::{ControlInputs, RigidBodyState};

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct GpuVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    /// x = metallic, y = roughness, z = emissive, w = receive_shadow (0/1)
    pub mat_params: [f32; 4],
}

impl GpuVertex {
    pub fn desc() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<GpuVertex>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 12,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 24,
                    shader_location: 2,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 40,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

pub struct GpuSceneData {
    pub world_vertices: Vec<GpuVertex>,
    pub world_indices: Vec<u32>,
    pub shadow_caster_vertices: Vec<GpuVertex>,
    pub shadow_caster_indices: Vec<u32>,
}

#[allow(clippy::too_many_arguments)]
pub fn build_scene_buffers(
    world: &SceneryWorld,
    tiles: &[&TerrainTile],
    aircraft_asset: &GltfAsset,
    cockpit_panel: &CockpitPanelSpec,
    state: &RigidBodyState,
    inputs: &ControlInputs,
    camera_mode: CameraMode,
    rebase: &RebaseFrame,
    lighting: &SkyLightingState,
    papi: Option<PapiIndication>,
) -> GpuSceneData {
    build_scene_buffers_with_wind(
        world,
        tiles,
        aircraft_asset,
        cockpit_panel,
        state,
        inputs,
        camera_mode,
        rebase,
        lighting,
        papi,
        240.0,
        5.0,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_scene_buffers_with_wind(
    world: &SceneryWorld,
    tiles: &[&TerrainTile],
    aircraft_asset: &GltfAsset,
    cockpit_panel: &CockpitPanelSpec,
    state: &RigidBodyState,
    inputs: &ControlInputs,
    camera_mode: CameraMode,
    rebase: &RebaseFrame,
    lighting: &SkyLightingState,
    papi: Option<PapiIndication>,
    wind_from_deg: f64,
    wind_speed_mps: f64,
) -> GpuSceneData {
    let mut world_vertices = Vec::with_capacity(48_000);
    let mut world_indices = Vec::with_capacity(120_000);
    let mut caster_vertices = Vec::with_capacity(8_000);
    let mut caster_indices = Vec::with_capacity(16_000);

    let rebase_n = (rebase.origin.cell_north * rebase.origin.cell_size_m) as f32;
    let rebase_e = (rebase.origin.cell_east * rebase.origin.cell_size_m) as f32;

    // 1. Streamed terrain tiles
    for tile in tiles {
        let base_v = world_vertices.len() as u32;
        for v in &tile.vertices {
            let is_water = v.elev_m <= 0.25;
            let mat = if is_water {
                [0.25, 0.14, 0.0, 1.0]
            } else {
                [0.02, 0.88, 0.0, 1.0]
            };
            world_vertices.push(GpuVertex {
                position: [v.east_m - rebase_e, v.elev_m, -(v.north_m - rebase_n)],
                normal: v.normal_yup,
                color: [v.color[0], v.color[1], v.color[2], 1.0],
                mat_params: mat,
            });
        }
        for &idx in &tile.indices {
            world_indices.push(base_v + idx);
        }
    }

    // 2. Airport runways, threshold piano keys, centerline dashes, PAPI, ALS, and helipads
    let lights_emissive = if lighting.runway_lights_on { 1.45 } else { 0.12 };
    for rwy in &world.airport.runways {
        let hdg = rwy.end_a.heading_true_deg as f32 * std::f32::consts::PI / 180.0;
        let dn = hdg.cos();
        let de = hdg.sin();
        let rn = -de;
        let re = dn;
        let hw = (rwy.width_m * 0.5) as f32;
        let elev = rwy.elevation_m as f32 + 0.12;
        let a_n = rwy.end_a.threshold_north_m as f32 - rebase_n;
        let a_e = rwy.end_a.threshold_east_m as f32 - rebase_e;
        let b_n = rwy.end_b.threshold_north_m as f32 - rebase_n;
        let b_e = rwy.end_b.threshold_east_m as f32 - rebase_e;

        let p0 = Vec3::new(a_e - re * hw, elev, -(a_n - rn * hw));
        let p1 = Vec3::new(a_e + re * hw, elev, -(a_n + rn * hw));
        let p2 = Vec3::new(b_e + re * hw, elev, -(b_n + rn * hw));
        let p3 = Vec3::new(b_e - re * hw, elev, -(b_n - rn * hw));
        let rwy_col = match rwy.surface {
            wd_scenery::SurfaceKind::Turf => [0.22, 0.40, 0.18, 1.0],
            wd_scenery::SurfaceKind::Gravel => [0.46, 0.43, 0.38, 1.0],
            _ => [0.15, 0.16, 0.18, 1.0],
        };
        push_quad(&mut world_vertices, &mut world_indices, p0, p1, p2, p3, Vec3::Y, rwy_col, [0.02, 0.86, 0.0, 1.0]);

        // Runway centerline dashes
        let len = rwy.length_m as f32;
        let mut s = 42.0_f32;
        while s + 24.0 < len - 42.0 {
            let cn0 = a_n + dn * s;
            let ce0 = a_e + de * s;
            let cn1 = a_n + dn * (s + 22.0);
            let ce1 = a_e + de * (s + 22.0);
            let c0 = Vec3::new(ce0 - re * 0.55, elev + 0.04, -(cn0 - rn * 0.55));
            let c1 = Vec3::new(ce0 + re * 0.55, elev + 0.04, -(cn0 + rn * 0.55));
            let c2 = Vec3::new(ce1 + re * 0.55, elev + 0.04, -(cn1 + rn * 0.55));
            let c3 = Vec3::new(ce1 - re * 0.55, elev + 0.04, -(cn1 - rn * 0.55));
            push_quad(&mut world_vertices, &mut world_indices, c0, c1, c2, c3, Vec3::Y, [0.92, 0.93, 0.95, 1.0], [0.0, 0.7, 0.0, 1.0]);
            s += 48.0;
        }

        // Edge lights every 80 m
        let mut le = 0.0_f32;
        while le <= len {
            let ln = a_n + dn * le;
            let le_pos = a_e + de * le;
            for side in [-1.0_f32, 1.0_f32] {
                let lp = Vec3::new(le_pos + re * (hw + 1.2) * side, elev + 0.45, -(ln + rn * (hw + 1.2) * side));
                push_box_to(&mut world_vertices, &mut world_indices, lp, Vec3::new(0.45, 0.45, 0.45), [1.0, 0.92, 0.65, 1.0], [0.0, 0.4, lights_emissive, 0.0]);
            }
            le += 80.0;
        }

        // PAPI 4-light box left of runway 300 m past end_a threshold
        let papi_n = a_n + dn * 300.0 - rn * (hw + 14.0);
        let papi_e = a_e + de * 300.0 - re * (hw + 14.0);
        let white_count = match papi.unwrap_or(PapiIndication::OnGlideTwoWhiteTwoRed) {
            PapiIndication::TooHighFourWhite => 4,
            PapiIndication::SlightlyHighThreeWhiteOneRed => 3,
            PapiIndication::OnGlideTwoWhiteTwoRed => 2,
            PapiIndication::SlightlyLowOneWhiteThreeRed => 1,
            PapiIndication::TooLowFourRed => 0,
        };
        for i in 0..4usize {
            let off = (i as f32 - 1.5) * 3.8;
            let lp = Vec3::new(papi_e - re * off, elev + 1.0, -(papi_n - rn * off));
            let col = if i < white_count {
                [1.0, 0.98, 0.92, 1.0]
            } else {
                [1.0, 0.14, 0.10, 1.0]
            };
            push_box_to(&mut world_vertices, &mut world_indices, lp, Vec3::new(0.95, 0.95, 0.95), col, [0.0, 0.2, 1.65, 0.0]);
        }

        // MALSR approach light bars extending 420 m prior to end_a threshold
        if rwy.end_a.has_approach_lights {
            for bar in 1..=7 {
                let s_back = bar as f32 * 60.0;
                let bn = a_n - dn * s_back;
                let be = a_e - de * s_back;
                let bar_w = if bar == 5 { 9.0 } else { 4.2 };
                let lp = Vec3::new(be, elev + 0.8, -bn);
                push_box_to(&mut world_vertices, &mut world_indices, lp, Vec3::new(bar_w, 0.45, 0.9), [0.95, 0.98, 1.0, 1.0], [0.0, 0.2, lights_emissive * 1.2, 0.0]);
            }
        }
    }

    // Helipads
    for pad in &world.airport.helipads {
        let px = pad.east_m as f32 - rebase_e;
        let pz = -(pad.north_m as f32 - rebase_n);
        let py = pad.elevation_m as f32 + 0.14;
        let r = pad.radius_m as f32;
        push_quad(
            &mut world_vertices,
            &mut world_indices,
            Vec3::new(px - r, py, pz - r),
            Vec3::new(px + r, py, pz - r),
            Vec3::new(px + r, py, pz + r),
            Vec3::new(px - r, py, pz + r),
            Vec3::Y,
            [0.36, 0.38, 0.42, 1.0],
            [0.05, 0.8, 0.0, 1.0],
        );
        // Painted yellow H marking
        let hr = r * 0.45;
        push_quad(
            &mut world_vertices,
            &mut world_indices,
            Vec3::new(px - hr, py + 0.04, pz - hr * 0.2),
            Vec3::new(px + hr, py + 0.04, pz - hr * 0.2),
            Vec3::new(px + hr, py + 0.04, pz + hr * 0.2),
            Vec3::new(px - hr, py + 0.04, pz + hr * 0.2),
            Vec3::Y,
            [0.95, 0.82, 0.18, 1.0],
            [0.0, 0.6, 0.1, 1.0],
        );
    }

    // 3. OSM arterial roads & buildings (cast shadows + receive shadows)
    for road in &world.roads {
        let sx = road.start_east_m - rebase_e;
        let sz = -(road.start_north_m - rebase_n);
        let ex = road.end_east_m - rebase_e;
        let ez = -(road.end_north_m - rebase_n);
        let dir = Vec3::new(ex - sx, 0.0, ez - sz);
        let len = dir.length().max(1.0);
        let right = Vec3::new(-dir.z / len, 0.0, dir.x / len) * (road.width_m * 0.5);
        let y0 = world.elevation_at(road.start_north_m as f64, road.start_east_m as f64) as f32 + 0.25;
        let y1 = world.elevation_at(road.end_north_m as f64, road.end_east_m as f64) as f32 + 0.25;
        push_quad(
            &mut world_vertices,
            &mut world_indices,
            Vec3::new(sx - right.x, y0, sz - right.z),
            Vec3::new(sx + right.x, y0, sz + right.z),
            Vec3::new(ex + right.x, y1, ez + right.z),
            Vec3::new(ex - right.x, y1, ez - right.z),
            Vec3::Y,
            [0.24, 0.25, 0.28, 1.0],
            [0.02, 0.9, 0.0, 1.0],
        );
    }

    for b in &world.buildings {
        let bx = b.east_m - rebase_e;
        let bz = -(b.north_m - rebase_n);
        let center = Vec3::new(bx, b.elevation_m + b.height_m * 0.5, bz);
        let ext = Vec3::new(b.half_d_m, b.height_m * 0.5, b.half_w_m);
        let col = [b.color[0], b.color[1], b.color[2], 1.0];
        push_box_to(&mut world_vertices, &mut world_indices, center, ext, col, [0.08, 0.72, 0.0, 1.0]);
        push_box_to(&mut caster_vertices, &mut caster_indices, center, ext, col, [0.0, 1.0, 0.0, 0.0]);
    }

    // 3b. Procedural airport scenery props (hangars, fuel tanks, beacon tower, vegetation, animated windsock)
    for prop in world.generate_props() {
        let px = prop.east_m - rebase_e;
        let pz = -(prop.north_m - rebase_n);
        let py = prop.elevation_m;
        let c = [prop.color[0], prop.color[1], prop.color[2], 1.0];
        match prop.kind {
            PropKind::Hangar => {
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 4.5, pz),
                    Vec3::new(11.0, 4.5, 9.0),
                    c,
                    [0.18, 0.55, 0.0, 1.0],
                );
                push_box_to(
                    &mut caster_vertices,
                    &mut caster_indices,
                    Vec3::new(px, py + 4.5, pz),
                    Vec3::new(11.0, 4.5, 9.0),
                    c,
                    [0.0, 1.0, 0.0, 0.0],
                );
            }
            PropKind::FuelTank => {
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 2.2, pz),
                    Vec3::new(2.2, 2.2, 4.2),
                    c,
                    [0.4, 0.35, 0.0, 1.0],
                );
            }
            PropKind::AirportBeacon => {
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 9.0, pz),
                    Vec3::new(0.6, 9.0, 0.6),
                    [0.72, 0.75, 0.78, 1.0],
                    [0.3, 0.5, 0.0, 1.0],
                );
                let pulse = if (state.sim_time_s * 1.4).sin() >= 0.0 { 1.0 } else { 0.25 };
                let emissive = if lighting.runway_lights_on { 0.95 } else { 0.35 };
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 18.6, pz),
                    Vec3::new(0.8, 0.8, 0.8),
                    [c[0], c[1], c[2], 1.0],
                    [0.0, 0.2, emissive * pulse, 0.0],
                );
            }
            PropKind::WindsockPole => {
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 3.2, pz),
                    Vec3::new(0.14, 3.2, 0.14),
                    [0.86, 0.86, 0.88, 1.0],
                    [0.2, 0.4, 0.0, 1.0],
                );
            }
            PropKind::ConiferTree => {
                let s = prop.scale;
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 2.0 * s, pz),
                    Vec3::new(0.5 * s, 2.0 * s, 0.5 * s),
                    [0.32, 0.21, 0.12, 1.0],
                    [0.0, 0.9, 0.0, 1.0],
                );
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 7.0 * s, pz),
                    Vec3::new(2.8 * s, 4.0 * s, 2.8 * s),
                    c,
                    [0.0, 0.85, 0.0, 1.0],
                );
            }
            PropKind::RedRockBoulder => {
                let s = prop.scale;
                push_box_to(
                    &mut world_vertices,
                    &mut world_indices,
                    Vec3::new(px, py + 1.4 * s, pz),
                    Vec3::new(2.6 * s, 1.4 * s, 2.1 * s),
                    c,
                    [0.0, 0.92, 0.0, 1.0],
                );
            }
        }
    }
    let ws_pose = world.compute_windsock_pose(wind_from_deg, wind_speed_mps);
    let ws_base = Vec3::new(
        ws_pose.east_m - rebase_e,
        ws_pose.elevation_m + 6.2,
        -(ws_pose.north_m - rebase_n),
    );
    let ws_tip = windsock_tip_offset_yup(&ws_pose, 2.8);
    let ws_mid = ws_base + ws_tip * 0.5;
    push_box_to(
        &mut world_vertices,
        &mut world_indices,
        ws_mid,
        Vec3::new((ws_tip.x.abs() * 0.45).max(0.35), 0.35, (ws_tip.z.abs() * 0.45).max(0.35)),
        [0.98, 0.40, 0.10, 1.0],
        [0.0, 0.7, 0.12, 0.0],
    );

    let ac_pos = rebase.to_render_yup(state.pos_ned_m);
    crate::runway_markings_and_traffic::append_runway_markings_and_taxi_lines(
        &mut world_vertices,
        &mut world_indices,
        world,
        rebase_n,
        rebase_e,
    );
    crate::terrain_details::append_terminal_architecture_and_hazards(
        &mut world_vertices,
        &mut world_indices,
        world,
        rebase_n,
        rebase_e,
    );
    crate::world_lighting::append_airport_lighting_and_sky_stars(
        &mut world_vertices,
        &mut world_indices,
        world,
        rebase_n,
        rebase_e,
        lighting,
        papi,
        state.sim_time_s,
        ac_pos,
    );
    let ground_y = world.elevation_at(state.pos_ned_m.x, state.pos_ned_m.y) as f32;
    let is_rotor =
        aircraft_asset.aircraft_id == "wd22_sparrowhawk" || aircraft_asset.aircraft_id == "wd412_alpine";
    crate::wet_weather_and_particles::append_weather_and_wake_effects_3d(
        &mut world_vertices,
        &mut world_indices,
        ac_pos,
        ground_y,
        11.0,
        state,
        lighting,
        is_rotor,
    );

    // 4. Soft volumetric-style cloud puffs around sky deck
    if lighting.cloud_coverage > 0.12 {
        let ac_yup = rebase.to_render_yup(state.pos_ned_m);
        let count = (lighting.cloud_coverage * 18.0) as i32;
        for i in 0..count {
            let angle = i as f32 * 0.75;
            let dist = 2200.0 + (i as f32 * 680.0);
            let cx = ac_yup.x + angle.cos() * dist;
            let cz = ac_yup.z + angle.sin() * dist;
            let cy = lighting.cloud_base_m + ((i % 3) as f32 * 160.0);
            let cw = 650.0 + (i % 4) as f32 * 180.0;
            let ch = 85.0 + (i % 2) as f32 * 45.0;
            push_box_to(
                &mut world_vertices,
                &mut world_indices,
                Vec3::new(cx, cy, cz),
                Vec3::new(cw, ch, cw * 0.7),
                [0.92, 0.94, 0.97, 0.72],
                [0.0, 0.98, 0.08, 0.0],
            );
        }
    }

    // 5. 3D Aircraft glTF Mesh + Animated Prop/Rotors + Control Surfaces + Shadow Casting
    let ac_pos = rebase.to_render_yup(state.pos_ned_m);
    let ac_rot = Mat4::from_ned_quat_to_yup(state.attitude);
    let ac_model = Mat4::from_translation(ac_pos) * ac_rot;

    for part in &aircraft_asset.parts {
        let mut part_mat = ac_model;
        let piv = Vec3::new(
            part.primitive.pivot[0],
            part.primitive.pivot[1],
            part.primitive.pivot[2],
        );
        match part.primitive.role {
            SubPartRole::PropellerOrMainRotor => {
                let spin = if state.rotor_rpm > 1.0 {
                    state.rotor_azimuth_rad as f32
                } else {
                    state.prop_azimuth_rad as f32
                };
                let rot_local = if state.rotor_rpm > 1.0 {
                    Mat4::from_rotation_y(spin)
                } else {
                    Mat4::from_rotation_z(spin)
                };
                part_mat = ac_model * Mat4::from_translation(piv) * rot_local * Mat4::from_translation(-piv);
            }
            SubPartRole::TailRotor => {
                let spin = (state.rotor_azimuth_rad * 4.5) as f32;
                part_mat = ac_model
                    * Mat4::from_translation(piv)
                    * Mat4::from_rotation_x(spin)
                    * Mat4::from_translation(-piv);
            }
            SubPartRole::AileronLeft => {
                part_mat = ac_model
                    * Mat4::from_translation(piv)
                    * Mat4::from_rotation_x((inputs.aileron as f32) * 0.35)
                    * Mat4::from_translation(-piv);
            }
            SubPartRole::AileronRight => {
                part_mat = ac_model
                    * Mat4::from_translation(piv)
                    * Mat4::from_rotation_x((-inputs.aileron as f32) * 0.35)
                    * Mat4::from_translation(-piv);
            }
            SubPartRole::Elevator => {
                part_mat = ac_model
                    * Mat4::from_translation(piv)
                    * Mat4::from_rotation_x((inputs.elevator as f32) * 0.35)
                    * Mat4::from_translation(-piv);
            }
            SubPartRole::Rudder => {
                part_mat = ac_model
                    * Mat4::from_translation(piv)
                    * Mat4::from_rotation_y((-inputs.rudder as f32) * 0.35)
                    * Mat4::from_translation(-piv);
            }
            SubPartRole::Flap => {
                part_mat = ac_model
                    * Mat4::from_translation(piv)
                    * Mat4::from_rotation_x((-state.flaps_actual as f32) * 0.55)
                    * Mat4::from_translation(-piv);
            }
            _ => {}
        }

        if camera_mode != CameraMode::Cockpit {
            let base_w = world_vertices.len() as u32;
            let base_c = caster_vertices.len() as u32;
            let mat = [part.primitive.metallic, part.primitive.roughness, 0.0, 1.0];
            for v in &part.primitive.vertices {
                let lp = Vec3::new(v.position[0], v.position[1], v.position[2]);
                let wp = part_mat.transform_point(lp);
                let wn = (part_mat
                    .mul_vec4(wd_math::Vec4::new(v.normal[0], v.normal[1], v.normal[2], 0.0))
                    .xyz())
                .normalized();
                let gv = GpuVertex {
                    position: wp.to_array(),
                    normal: wn.to_array(),
                    color: v.color,
                    mat_params: mat,
                };
                world_vertices.push(gv);
                caster_vertices.push(gv);
            }
            for &idx in &part.primitive.indices {
                world_indices.push(base_w + idx);
                caster_indices.push(base_c + idx);
            }
        }
    }

    // 6. 3D Animated Cockpit Interior in Cockpit camera mode
    if camera_mode == CameraMode::Cockpit {
        let is_rotor = aircraft_asset.aircraft_id == "wd22_sparrowhawk"
            || aircraft_asset.aircraft_id == "wd412_alpine";
        crate::cockpit_3d::append_cockpit_3d(
            &mut world_vertices,
            &mut world_indices,
            cockpit_panel,
            ac_model,
            inputs,
            state,
            is_rotor,
        );
    }

    GpuSceneData {
        world_vertices,
        world_indices,
        shadow_caster_vertices: caster_vertices,
        shadow_caster_indices: caster_indices,
    }
}

#[allow(clippy::too_many_arguments)]
fn push_quad(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    p3: Vec3,
    normal: Vec3,
    color: [f32; 4],
    mat: [f32; 4],
) {
    let base = verts.len() as u32;
    let n = normal.to_array();
    for p in [p0, p1, p2, p3] {
        verts.push(GpuVertex {
            position: p.to_array(),
            normal: n,
            color,
            mat_params: mat,
        });
    }
    inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
}

pub(crate) fn push_box_to(
    verts: &mut Vec<GpuVertex>,
    inds: &mut Vec<u32>,
    c: Vec3,
    h: Vec3,
    color: [f32; 4],
    mat: [f32; 4],
) {
    let faces = [
        (Vec3::X, [Vec3::new(h.x, -h.y, h.z), Vec3::new(h.x, -h.y, -h.z), Vec3::new(h.x, h.y, -h.z), Vec3::new(h.x, h.y, h.z)]),
        (-Vec3::X, [Vec3::new(-h.x, -h.y, -h.z), Vec3::new(-h.x, -h.y, h.z), Vec3::new(-h.x, h.y, h.z), Vec3::new(-h.x, h.y, -h.z)]),
        (Vec3::Y, [Vec3::new(-h.x, h.y, h.z), Vec3::new(h.x, h.y, h.z), Vec3::new(h.x, h.y, -h.z), Vec3::new(-h.x, h.y, -h.z)]),
        (-Vec3::Y, [Vec3::new(-h.x, -h.y, -h.z), Vec3::new(h.x, -h.y, -h.z), Vec3::new(h.x, -h.y, h.z), Vec3::new(-h.x, -h.y, h.z)]),
        (Vec3::Z, [Vec3::new(-h.x, -h.y, h.z), Vec3::new(h.x, -h.y, h.z), Vec3::new(h.x, h.y, h.z), Vec3::new(-h.x, h.y, h.z)]),
        (-Vec3::Z, [Vec3::new(h.x, -h.y, -h.z), Vec3::new(-h.x, -h.y, -h.z), Vec3::new(-h.x, h.y, -h.z), Vec3::new(h.x, h.y, -h.z)]),
    ];
    for (n, q) in faces {
        push_quad(verts, inds, c + q[0], c + q[1], c + q[2], c + q[3], n, color, mat);
    }
}
