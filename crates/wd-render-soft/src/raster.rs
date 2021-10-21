//! Z-buffered CPU triangle rasterizer for terrain, runways, aircraft, shadows, and HUD.

use crate::font::{draw_line_2d, draw_rect, draw_text};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::path::Path;
use std::time::Instant;
use thiserror::Error;
use wd_aircraft::{GltfAsset, SubPartRole};
use wd_cockpit::{AccessibilitySettings, CameraMode, CameraPose, CockpitInstruments};
use wd_math::{Mat4, RebaseFrame, Vec3, Vec4};
use wd_scenery::{windsock_tip_offset_yup, PapiIndication, PropKind, SceneryWorld, SkyLightingState, TerrainTile};
use wd_sim::RigidBodyState;

#[derive(Debug, Error)]
pub enum SoftRenderError {
    #[error("PNG encoding/IO error: {0}")]
    Io(String),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SoftFrameOutput {
    pub width: u32,
    pub height: u32,
    pub backend: String,
    pub triangle_count: u64,
    pub render_time_ms: f64,
    pub frame_sha256: String,
    #[serde(skip)]
    pub rgba: Vec<u8>,
}

impl SoftFrameOutput {
    pub fn write_png(&self, path: &Path) -> Result<(), SoftRenderError> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| SoftRenderError::Io(e.to_string()))?;
        }
        let file = std::fs::File::create(path).map_err(|e| SoftRenderError::Io(e.to_string()))?;
        let w = std::io::BufWriter::new(file);
        let mut enc = png::Encoder::new(w, self.width, self.height);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().map_err(|e| SoftRenderError::Io(e.to_string()))?;
        writer
            .write_image_data(&self.rgba)
            .map_err(|e| SoftRenderError::Io(e.to_string()))?;
        Ok(())
    }
}

pub struct SoftwareRenderer {
    pub width: u32,
    pub height: u32,
    zbuf: Vec<f32>,
    rgba: Vec<u8>,
    triangle_count: u64,
}

impl SoftwareRenderer {
    pub fn new(width: u32, height: u32) -> Self {
        let w = width.max(160);
        let h = height.max(120);
        let n = (w * h) as usize;
        Self {
            width: w,
            height: h,
            zbuf: vec![1.0; n],
            rgba: vec![0; n * 4],
            triangle_count: 0,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_scene(
        &mut self,
        world: &SceneryWorld,
        tiles: &[&TerrainTile],
        aircraft_asset: &GltfAsset,
        state: &RigidBodyState,
        camera_mode: CameraMode,
        pose: CameraPose,
        rebase: &RebaseFrame,
        lighting: &SkyLightingState,
        instruments: &CockpitInstruments,
        a11y: &AccessibilitySettings,
    ) -> SoftFrameOutput {
        let t0 = Instant::now();
        self.zbuf.fill(1.0);
        self.triangle_count = 0;

        let aspect = self.width as f32 / self.height as f32;
        let view = pose.view_matrix();
        let proj = pose.proj_matrix(aspect);
        let view_proj = proj * view;

        self.draw_sky_background(lighting, &view_proj, pose);

        // Rasterize streamed terrain tiles
        let rebase_n = (rebase.origin.cell_north * rebase.origin.cell_size_m) as f32;
        let rebase_e = (rebase.origin.cell_east * rebase.origin.cell_size_m) as f32;
        for tile in tiles {
            for tri in tile.indices.chunks_exact(3) {
                let v0 = tile.vertices[tri[0] as usize];
                let v1 = tile.vertices[tri[1] as usize];
                let v2 = tile.vertices[tri[2] as usize];
                let p0 = Vec3::new(v0.east_m - rebase_e, v0.elev_m, -(v0.north_m - rebase_n));
                let p1 = Vec3::new(v1.east_m - rebase_e, v1.elev_m, -(v1.north_m - rebase_n));
                let p2 = Vec3::new(v2.east_m - rebase_e, v2.elev_m, -(v2.north_m - rebase_n));

                let avg_c = [
                    (v0.color[0] + v1.color[0] + v2.color[0]) / 3.0,
                    (v0.color[1] + v1.color[1] + v2.color[1]) / 3.0,
                    (v0.color[2] + v1.color[2] + v2.color[2]) / 3.0,
                ];
                let n = Vec3::new(v0.normal_yup[0], v0.normal_yup[1], v0.normal_yup[2]).normalized();
                let shaded = shade_color(avg_c, n, p0, pose.eye_rebased_yup, lighting);
                self.raster_world_tri(p0, p1, p2, shaded, &view, &proj);
            }
        }

        // Rasterize airport runway strip & centerline markings explicitly for high clarity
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
            let rwy_col = shade_color([0.16, 0.17, 0.19], Vec3::Y, p0, pose.eye_rebased_yup, lighting);
            self.raster_world_tri(p0, p1, p2, rwy_col, &view, &proj);
            self.raster_world_tri(p0, p2, p3, rwy_col, &view, &proj);

            // Centerline white dashes
            let len = rwy.length_m as f32;
            let mut s = 40.0_f32;
            while s + 25.0 < len - 40.0 {
                let cn0 = a_n + dn * s;
                let ce0 = a_e + de * s;
                let cn1 = a_n + dn * (s + 22.0);
                let ce1 = a_e + de * (s + 22.0);
                let c0 = Vec3::new(ce0 - re * 0.6, elev + 0.06, -(cn0 - rn * 0.6));
                let c1 = Vec3::new(ce0 + re * 0.6, elev + 0.06, -(cn0 + rn * 0.6));
                let c2 = Vec3::new(ce1 + re * 0.6, elev + 0.06, -(cn1 + rn * 0.6));
                let c3 = Vec3::new(ce1 - re * 0.6, elev + 0.06, -(cn1 - rn * 0.6));
                self.raster_world_tri(c0, c1, c2, [235, 238, 242, 255], &view, &proj);
                self.raster_world_tri(c0, c2, c3, [235, 238, 242, 255], &view, &proj);
                s += 50.0;
            }
        }

        // Rasterize nearby OSM buildings (culled within 5 km of camera)
        for b in &world.buildings {
            let bx = b.east_m - rebase_e;
            let bz = -(b.north_m - rebase_n);
            let dist_sq = (bx - pose.eye_rebased_yup.x).powi(2) + (bz - pose.eye_rebased_yup.z).powi(2);
            if dist_sq > 5000.0 * 5000.0 {
                continue;
            }
            self.raster_building_box(
                Vec3::new(bx, b.elevation_m, bz),
                b.half_d_m,
                b.height_m,
                b.half_w_m,
                b.color,
                &view,
                &proj,
                lighting,
                pose.eye_rebased_yup,
            );
        }

        // Rasterize nearby airport props (hangars, fuel tanks, beacon, windsock)
        for prop in world.generate_props() {
            let px = prop.east_m - rebase_e;
            let pz = -(prop.north_m - rebase_n);
            let dist_sq = (px - pose.eye_rebased_yup.x).powi(2) + (pz - pose.eye_rebased_yup.z).powi(2);
            if dist_sq > 4500.0 * 4500.0 {
                continue;
            }
            let (hx, hy, hz) = match prop.kind {
                PropKind::Hangar => (10.0, 8.0, 8.0),
                PropKind::FuelTank => (2.0, 4.0, 3.8),
                PropKind::AirportBeacon => (0.8, 17.0, 0.8),
                PropKind::WindsockPole => (0.2, 6.0, 0.2),
                PropKind::ConiferTree => (2.4 * prop.scale, 8.0 * prop.scale, 2.4 * prop.scale),
                PropKind::RedRockBoulder => (2.2 * prop.scale, 2.5 * prop.scale, 1.8 * prop.scale),
            };
            self.raster_building_box(
                Vec3::new(px, prop.elevation_m, pz),
                hx,
                hy,
                hz,
                prop.color,
                &view,
                &proj,
                lighting,
                pose.eye_rebased_yup,
            );
        }
        let ws_pose = world.compute_windsock_pose(240.0, 5.0);
        let ws_tip = windsock_tip_offset_yup(&ws_pose, 2.6);
        let ws_x = ws_pose.east_m - rebase_e + ws_tip.x * 0.5;
        let ws_z = -(ws_pose.north_m - rebase_n) + ws_tip.z * 0.5;
        self.raster_building_box(
            Vec3::new(ws_x, ws_pose.elevation_m + 5.8, ws_z),
            ws_tip.x.abs().max(0.5) * 0.5,
            0.7,
            ws_tip.z.abs().max(0.5) * 0.5,
            [0.98, 0.40, 0.10],
            &view,
            &proj,
            lighting,
            pose.eye_rebased_yup,
        );

        // Rasterize aircraft mesh (and ground shadow!) when in external camera modes
        if camera_mode != CameraMode::Cockpit {
            let ac_pos = rebase.to_render_yup(state.pos_ned_m);
            let ac_rot = Mat4::from_ned_quat_to_yup(state.attitude);
            let ac_model = Mat4::from_translation(ac_pos) * ac_rot;

            // Ground shadow projection onto ground beneath aircraft
            let ground_h = world.elevation_at(state.pos_ned_m.x, state.pos_ned_m.y) as f32 + 0.18;
            let r_shadow = (aircraft_asset.bounding_radius_m * 0.55).clamp(2.0, 14.0);
            let sx = ac_pos.x;
            let sz = ac_pos.z;
            let s0 = Vec3::new(sx - r_shadow, ground_h, sz - r_shadow * 0.6);
            let s1 = Vec3::new(sx + r_shadow, ground_h, sz - r_shadow * 0.6);
            let s2 = Vec3::new(sx + r_shadow, ground_h, sz + r_shadow * 0.6);
            let s3 = Vec3::new(sx - r_shadow, ground_h, sz + r_shadow * 0.6);
            self.raster_world_tri(s0, s1, s2, [24, 28, 34, 255], &view, &proj);
            self.raster_world_tri(s0, s2, s3, [24, 28, 34, 255], &view, &proj);

            for part in &aircraft_asset.parts {
                let mut part_mat = ac_model;
                if part.primitive.role == SubPartRole::PropellerOrMainRotor {
                    let spin = if state.rotor_rpm > 1.0 {
                        state.rotor_azimuth_rad as f32
                    } else {
                        state.prop_azimuth_rad as f32
                    };
                    let piv = Vec3::new(
                        part.primitive.pivot[0],
                        part.primitive.pivot[1],
                        part.primitive.pivot[2],
                    );
                    let rot_local = if state.rotor_rpm > 1.0 {
                        Mat4::from_rotation_y(spin)
                    } else {
                        Mat4::from_rotation_z(spin)
                    };
                    part_mat = ac_model
                        * Mat4::from_translation(piv)
                        * rot_local
                        * Mat4::from_translation(-piv);
                }

                for tri in part.primitive.indices.chunks_exact(3) {
                    let v0 = part.primitive.vertices[tri[0] as usize];
                    let v1 = part.primitive.vertices[tri[1] as usize];
                    let v2 = part.primitive.vertices[tri[2] as usize];
                    let p0 = part_mat.transform_point(Vec3::new(v0.position[0], v0.position[1], v0.position[2]));
                    let p1 = part_mat.transform_point(Vec3::new(v1.position[0], v1.position[1], v1.position[2]));
                    let p2 = part_mat.transform_point(Vec3::new(v2.position[0], v2.position[1], v2.position[2]));
                    let n = (p1 - p0).cross(p2 - p0).normalized();
                    let base = [v0.color[0], v0.color[1], v0.color[2]];
                    let shaded = shade_color(base, n, p0, pose.eye_rebased_yup, lighting);
                    self.raster_world_tri(p0, p1, p2, shaded, &view, &proj);
                }
            }
        }

        // Atmospheric cloud horizon band, rain streaks, and solar glint
        let ground_y = world.elevation_at(state.pos_ned_m.x, state.pos_ned_m.y);
        let agl_m = (-state.pos_ned_m.z - ground_y).max(0.0);
        let _ = crate::shaders_and_particles::apply_soft_atmosphere_and_particles(
            &mut self.rgba,
            self.width,
            self.height,
            lighting,
            state.sim_time_s,
            instruments.ias_kt,
            agl_m,
            state.rotor_rpm > 1.0,
        );

        // Crisp HUD / cockpit instrument readout overlay
        self.draw_hud_overlay(instruments, a11y, camera_mode);
        crate::cockpit_2d::draw_extended_software_cockpit(
            &mut self.rgba,
            self.width,
            self.height,
            instruments,
            a11y,
            camera_mode,
        );

        let digest = Sha256::digest(&self.rgba);
        let frame_sha256: String = digest.iter().map(|b| format!("{:02x}", b)).collect();
        SoftFrameOutput {
            width: self.width,
            height: self.height,
            backend: "cpu-software-reference".into(),
            triangle_count: self.triangle_count,
            render_time_ms: t0.elapsed().as_secs_f64() * 1000.0,
            frame_sha256,
            rgba: self.rgba.clone(),
        }
    }

    fn draw_sky_background(&mut self, lighting: &SkyLightingState, _vp: &Mat4, pose: CameraPose) {
        let pitch_shift = ((pose.target_rebased_yup.y - pose.eye_rebased_yup.y)
            / (pose.target_rebased_yup - pose.eye_rebased_yup).length().max(1.0))
            .clamp(-0.8, 0.8);
        let horizon_y = (self.height as f32 * (0.50 + pitch_shift * 0.45)) as i32;

        for y in 0..self.height {
            let t = ((horizon_y - y as i32) as f32 / (self.height as f32 * 0.6)).clamp(0.0, 1.0);
            let r = lighting.sky_horizon[0] * (1.0 - t) + lighting.sky_zenith[0] * t;
            let g = lighting.sky_horizon[1] * (1.0 - t) + lighting.sky_zenith[1] * t;
            let b = lighting.sky_horizon[2] * (1.0 - t) + lighting.sky_zenith[2] * t;
            let rgb = [
                (r.clamp(0.0, 1.0) * 255.0) as u8,
                (g.clamp(0.0, 1.0) * 255.0) as u8,
                (b.clamp(0.0, 1.0) * 255.0) as u8,
                255u8,
            ];
            let row_start = (y * self.width * 4) as usize;
            for x in 0..self.width {
                let idx = row_start + (x * 4) as usize;
                self.rgba[idx..idx + 4].copy_from_slice(&rgb);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn raster_building_box(
        &mut self,
        base_center: Vec3,
        hx: f32,
        hy: f32,
        hz: f32,
        color: [f32; 3],
        view: &Mat4,
        proj: &Mat4,
        lighting: &SkyLightingState,
        eye: Vec3,
    ) {
        let x0 = base_center.x - hx;
        let x1 = base_center.x + hx;
        let y0 = base_center.y;
        let y1 = base_center.y + hy;
        let z0 = base_center.z - hz;
        let z1 = base_center.z + hz;

        let faces = [
            (Vec3::Y, [Vec3::new(x0, y1, z1), Vec3::new(x1, y1, z1), Vec3::new(x1, y1, z0), Vec3::new(x0, y1, z0)]),
            (Vec3::X, [Vec3::new(x1, y0, z1), Vec3::new(x1, y0, z0), Vec3::new(x1, y1, z0), Vec3::new(x1, y1, z1)]),
            (-Vec3::X, [Vec3::new(x0, y0, z0), Vec3::new(x0, y0, z1), Vec3::new(x0, y1, z1), Vec3::new(x0, y1, z0)]),
            (Vec3::Z, [Vec3::new(x0, y0, z1), Vec3::new(x1, y0, z1), Vec3::new(x1, y1, z1), Vec3::new(x0, y1, z1)]),
            (-Vec3::Z, [Vec3::new(x1, y0, z0), Vec3::new(x0, y0, z0), Vec3::new(x0, y1, z0), Vec3::new(x1, y1, z0)]),
        ];
        for (n, q) in faces {
            let shaded = shade_color(color, n, q[0], eye, lighting);
            self.raster_world_tri(q[0], q[1], q[2], shaded, view, proj);
            self.raster_world_tri(q[0], q[2], q[3], shaded, view, proj);
        }
    }

    fn raster_world_tri(&mut self, p0: Vec3, p1: Vec3, p2: Vec3, rgba: [u8; 4], view: &Mat4, proj: &Mat4) {
        let v0 = view.transform_point(p0);
        let v1 = view.transform_point(p1);
        let v2 = view.transform_point(p2);

        // Simple near-plane rejection (camera looks down -Z in right-handed view space)
        let near = -0.35_f32;
        if v0.z > near || v1.z > near || v2.z > near {
            return;
        }

        let c0 = proj.mul_vec4(Vec4::new(v0.x, v0.y, v0.z, 1.0));
        let c1 = proj.mul_vec4(Vec4::new(v1.x, v1.y, v1.z, 1.0));
        let c2 = proj.mul_vec4(Vec4::new(v2.x, v2.y, v2.z, 1.0));
        if c0.w <= 0.001 || c1.w <= 0.001 || c2.w <= 0.001 {
            return;
        }

        let ndc0 = Vec3::new(c0.x / c0.w, c0.y / c0.w, c0.z / c0.w);
        let ndc1 = Vec3::new(c1.x / c1.w, c1.y / c1.w, c1.z / c1.w);
        let ndc2 = Vec3::new(c2.x / c2.w, c2.y / c2.w, c2.z / c2.w);

        let wf = self.width as f32;
        let hf = self.height as f32;
        let sx0 = (ndc0.x * 0.5 + 0.5) * wf;
        let sy0 = (0.5 - ndc0.y * 0.5) * hf;
        let sx1 = (ndc1.x * 0.5 + 0.5) * wf;
        let sy1 = (0.5 - ndc1.y * 0.5) * hf;
        let sx2 = (ndc2.x * 0.5 + 0.5) * wf;
        let sy2 = (0.5 - ndc2.y * 0.5) * hf;

        let area = edge_fn(sx0, sy0, sx1, sy1, sx2, sy2);
        if area.abs() < 0.25 {
            return;
        }

        let min_x = sx0.min(sx1).min(sx2).floor().max(0.0) as i32;
        let max_x = sx0.max(sx1).max(sx2).ceil().min(wf - 1.0) as i32;
        let min_y = sy0.min(sy1).min(sy2).floor().max(0.0) as i32;
        let max_y = sy0.max(sy1).max(sy2).ceil().min(hf - 1.0) as i32;
        if min_x > max_x || min_y > max_y {
            return;
        }

        self.triangle_count += 1;
        let inv_area = 1.0 / area;

        for py in min_y..=max_y {
            let fy = py as f32 + 0.5;
            for px in min_x..=max_x {
                let fx = px as f32 + 0.5;
                let w0 = edge_fn(sx1, sy1, sx2, sy2, fx, fy) * inv_area;
                let w1 = edge_fn(sx2, sy2, sx0, sy0, fx, fy) * inv_area;
                let w2 = edge_fn(sx0, sy0, sx1, sy1, fx, fy) * inv_area;
                if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
                    let z = w0 * ndc0.z + w1 * ndc1.z + w2 * ndc2.z;
                    let idx = (py as u32 * self.width + px as u32) as usize;
                    if z >= 0.0 && z < self.zbuf[idx] {
                        self.zbuf[idx] = z;
                        let p_idx = idx * 4;
                        self.rgba[p_idx..p_idx + 4].copy_from_slice(&rgba);
                    }
                }
            }
        }
    }

    fn draw_hud_overlay(
        &mut self,
        inst: &CockpitInstruments,
        a11y: &AccessibilitySettings,
        cam: CameraMode,
    ) {
        let w = self.width;
        let h = self.height;
        let scale = if a11y.hud_font_scale > 1.25 { 2 } else { 1 };
        let bg = if a11y.high_contrast_gauges {
            [10, 12, 16, 220]
        } else {
            [14, 20, 28, 175]
        };
        let fg = if a11y.high_contrast_gauges {
            [255, 255, 110, 255]
        } else {
            [230, 245, 255, 255]
        };

        // Top-left PFD telemetry bar
        draw_rect(&mut self.rgba, w, h, 8, 8, 280, 56, bg);
        draw_text(
            &mut self.rgba,
            w,
            h,
            16,
            14,
            &format!("IAS {:03.0} KT  ALT {:05.0} FT", inst.ias_kt, inst.baro_alt_ft),
            scale,
            fg,
        );
        draw_text(
            &mut self.rgba,
            w,
            h,
            16,
            30,
            &format!("HDG {:03.0}  VSI {:+05.0} FPM", inst.heading_mag_deg, inst.vsi_fpm),
            scale,
            fg,
        );
        let power_str = if inst.rotor_rpm_pct > 1.0 {
            format!("RRPM {:.0}%  CAM {}", inst.rotor_rpm_pct, cam.display_name())
        } else {
            format!("PWR {:.0}%  FLP {:.0}  CAM {}", inst.engine_rpm_or_n1_pct, inst.flaps_deg, cam.display_name())
        };
        draw_text(&mut self.rgba, w, h, 16, 46, &power_str, scale, fg);

        // Center artificial horizon pitch/roll indicator
        let cx = (w / 2) as i32;
        let cy = (h / 2) as i32;
        let bank_rad = inst.roll_deg as f32 * std::f32::consts::PI / 180.0;
        let pitch_px = (inst.pitch_deg as f32 * 2.5).clamp(-45.0, 45.0);
        let dx = (bank_rad.cos() * 44.0) as i32;
        let dy = (bank_rad.sin() * 44.0) as i32;
        let hy = cy + pitch_px as i32;
        draw_line_2d(&mut self.rgba, w, h, cx - dx, hy + dy, cx + dx, hy - dy, [90, 240, 140, 230]);
        draw_rect(&mut self.rgba, w, h, cx - 3, cy - 3, 6, 6, [255, 220, 40, 240]);

        // PAPI indicator top-right
        if let Some(papi) = inst.papi {
            draw_rect(&mut self.rgba, w, h, w as i32 - 220, 8, 212, 26, bg);
            draw_text(
                &mut self.rgba,
                w,
                h,
                w as i32 - 212,
                16,
                a11y.papi_label(papi),
                1,
                match papi {
                    PapiIndication::OnGlideTwoWhiteTwoRed => [120, 255, 140, 255],
                    _ => [255, 210, 90, 255],
                },
            );
        }
    }
}

#[inline]
fn edge_fn(ax: f32, ay: f32, bx: f32, by: f32, px: f32, py: f32) -> f32 {
    (px - ax) * (by - ay) - (py - ay) * (bx - ax)
}

fn shade_color(
    base_rgb: [f32; 3],
    normal: Vec3,
    world_pos: Vec3,
    eye: Vec3,
    lighting: &SkyLightingState,
) -> [u8; 4] {
    let ndotl = normal.dot(lighting.sun_dir_yup).max(0.0);
    let sun_lit = lighting.sun_intensity * ndotl;
    let amb = lighting.ambient_intensity;
    let lit = [
        base_rgb[0] * (amb + sun_lit * lighting.sun_color[0]),
        base_rgb[1] * (amb + sun_lit * lighting.sun_color[1]),
        base_rgb[2] * (amb + sun_lit * lighting.sun_color[2]),
    ];

    let dist = (world_pos - eye).length();
    let fog = (1.0 - (-dist * lighting.fog_density).exp()).clamp(0.0, 0.92);
    let r = lit[0] * (1.0 - fog) + lighting.sky_horizon[0] * fog;
    let g = lit[1] * (1.0 - fog) + lighting.sky_horizon[1] * fog;
    let b = lit[2] * (1.0 - fog) + lighting.sky_horizon[2] * fog;
    [
        (r.clamp(0.0, 1.0) * 255.0) as u8,
        (g.clamp(0.0, 1.0) * 255.0) as u8,
        (b.clamp(0.0, 1.0) * 255.0) as u8,
        255,
    ]
}
