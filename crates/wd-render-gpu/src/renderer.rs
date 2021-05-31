//! Hardware wgpu renderer supporting both live interactive surfaces and offscreen PNG readback.

use crate::scene::{GpuSceneData, GpuVertex};
use bytemuck::{Pod, Zeroable};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::path::Path;
use std::time::Instant;
use thiserror::Error;
use wd_cockpit::CameraPose;
use wd_math::{Mat4, Vec3};
use wd_scenery::SkyLightingState;
use wgpu::util::DeviceExt;

pub const SHADOW_MAP_SIZE: u32 = 2048;

#[derive(Debug, Error)]
pub enum GpuRenderError {
    #[error("no compatible hardware or Vulkan/Metal GPU adapter available")]
    NoAdapter,
    #[error("wgpu device initialization failed: {0}")]
    DeviceInit(String),
    #[error("PNG / buffer readback failed: {0}")]
    Io(String),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GpuAdapterMetadata {
    pub name: String,
    pub backend: String,
    pub device_type: String,
    pub driver: String,
    pub driver_info: String,
    pub is_hardware_gpu: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GpuFrameOutput {
    pub width: u32,
    pub height: u32,
    pub adapter: GpuAdapterMetadata,
    pub render_time_ms: f64,
    pub vertex_count: usize,
    pub index_count: usize,
    pub frame_sha256: String,
    #[serde(skip)]
    pub rgba: Vec<u8>,
}

impl GpuFrameOutput {
    pub fn write_png(&self, path: &Path) -> Result<(), GpuRenderError> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| GpuRenderError::Io(e.to_string()))?;
        }
        let file = std::fs::File::create(path).map_err(|e| GpuRenderError::Io(e.to_string()))?;
        let w = std::io::BufWriter::new(file);
        let mut enc = png::Encoder::new(w, self.width, self.height);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().map_err(|e| GpuRenderError::Io(e.to_string()))?;
        writer
            .write_image_data(&self.rgba)
            .map_err(|e| GpuRenderError::Io(e.to_string()))?;
        Ok(())
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct SkyUniforms {
    inv_view_proj: [[f32; 4]; 4],
    sun_dir: [f32; 4],
    sun_color: [f32; 4],
    sky_zenith: [f32; 4],
    sky_horizon: [f32; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct ShadowUniforms {
    light_view_proj: [[f32; 4]; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct SceneUniforms {
    view_proj: [[f32; 4]; 4],
    light_view_proj: [[f32; 4]; 4],
    eye_pos: [f32; 4],
    sun_dir: [f32; 4],
    sun_color: [f32; 4],
    ambient_info: [f32; 4],
    fog_color: [f32; 4],
}

pub struct GpuRenderer {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub color_format: wgpu::TextureFormat,
    pub adapter_meta: GpuAdapterMetadata,
    sky_pipeline: wgpu::RenderPipeline,
    sky_uniform_buf: wgpu::Buffer,
    sky_bind_group: wgpu::BindGroup,
    shadow_pipeline: wgpu::RenderPipeline,
    shadow_uniform_buf: wgpu::Buffer,
    shadow_bind_group: wgpu::BindGroup,
    shadow_view: wgpu::TextureView,
    world_pipeline: wgpu::RenderPipeline,
    world_uniform_buf: wgpu::Buffer,
    world_uniform_bg: wgpu::BindGroup,
    world_shadow_bg: wgpu::BindGroup,
    depth_texture: wgpu::Texture,
    depth_view: wgpu::TextureView,
    pub width: u32,
    pub height: u32,
    offscreen_tex: Option<wgpu::Texture>,
}

impl GpuRenderer {
    pub fn new_offscreen(width: u32, height: u32) -> Result<Self, GpuRenderError> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor::default());
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        }))
        .ok_or(GpuRenderError::NoAdapter)?;

        let format = wgpu::TextureFormat::Rgba8UnormSrgb;
        let mut renderer = Self::from_adapter(&adapter, format, width.max(160), height.max(120))?;
        let tex = renderer.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("offscreen_color"),
            size: wgpu::Extent3d {
                width: renderer.width,
                height: renderer.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        renderer.offscreen_tex = Some(tex);
        Ok(renderer)
    }

    pub fn from_adapter(
        adapter: &wgpu::Adapter,
        color_format: wgpu::TextureFormat,
        width: u32,
        height: u32,
    ) -> Result<Self, GpuRenderError> {
        let info = adapter.get_info();
        let adapter_meta = GpuAdapterMetadata {
            name: info.name.clone(),
            backend: format!("{:?}", info.backend),
            device_type: format!("{:?}", info.device_type),
            driver: info.driver.clone(),
            driver_info: info.driver_info.clone(),
            is_hardware_gpu: matches!(
                info.device_type,
                wgpu::DeviceType::IntegratedGpu | wgpu::DeviceType::DiscreteGpu | wgpu::DeviceType::VirtualGpu
            ),
        };

        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: Some("windward_gpu_device"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::default(),
                memory_hints: wgpu::MemoryHints::Performance,
            },
            None,
        ))
        .map_err(|e| GpuRenderError::DeviceInit(e.to_string()))?;

        // Depth & shadow textures
        let depth_format = wgpu::TextureFormat::Depth32Float;
        let depth_texture = create_depth_tex(&device, width, height, depth_format, "main_depth");
        let depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let shadow_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow_depth_2048"),
            size: wgpu::Extent3d {
                width: SHADOW_MAP_SIZE,
                height: SHADOW_MAP_SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: depth_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_view = shadow_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let shadow_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow_cmp_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });

        // 1. Sky pipeline
        let sky_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sky_wgsl"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders/sky.wgsl").into()),
        });
        let sky_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sky_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let sky_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("sky_uniform_buf"),
            contents: bytemuck::bytes_of(&SkyUniforms::zeroed()),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let sky_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sky_bg"),
            layout: &sky_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: sky_uniform_buf.as_entire_binding(),
            }],
        });
        let sky_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky_pl"),
            bind_group_layouts: &[&sky_bgl],
            push_constant_ranges: &[],
        });
        let sky_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky_pipeline"),
            layout: Some(&sky_pl),
            vertex: wgpu::VertexState {
                module: &sky_shader,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &sky_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_format,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        // 2. Shadow pipeline
        let shadow_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shadow_wgsl"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders/shadow.wgsl").into()),
        });
        let shadow_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let shadow_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("shadow_uniform_buf"),
            contents: bytemuck::bytes_of(&ShadowUniforms::zeroed()),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let shadow_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow_bg"),
            layout: &shadow_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: shadow_uniform_buf.as_entire_binding(),
            }],
        });
        let shadow_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow_pl"),
            bind_group_layouts: &[&shadow_bgl],
            push_constant_ranges: &[],
        });
        let shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow_pipeline"),
            layout: Some(&shadow_pl),
            vertex: wgpu::VertexState {
                module: &shadow_shader,
                entry_point: Some("vs_main"),
                buffers: &[GpuVertex::desc()],
                compilation_options: Default::default(),
            },
            fragment: None,
            primitive: wgpu::PrimitiveState {
                cull_mode: Some(wgpu::Face::Back),
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_format,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState {
                    constant: 2,
                    slope_scale: 2.0,
                    clamp: 0.0,
                },
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        // 3. World pipeline
        let world_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("world_wgsl"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders/world.wgsl").into()),
        });
        let world_u_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("world_u_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let world_shadow_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("world_shadow_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
            ],
        });
        let world_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("world_uniform_buf"),
            contents: bytemuck::bytes_of(&SceneUniforms::zeroed()),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let world_uniform_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("world_u_bg"),
            layout: &world_u_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: world_uniform_buf.as_entire_binding(),
            }],
        });
        let world_shadow_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("world_shadow_bg"),
            layout: &world_shadow_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&shadow_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                },
            ],
        });
        let world_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("world_pl"),
            bind_group_layouts: &[&world_u_bgl, &world_shadow_bgl],
            push_constant_ranges: &[],
        });
        let world_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("world_pipeline"),
            layout: Some(&world_pl),
            vertex: wgpu::VertexState {
                module: &world_shader,
                entry_point: Some("vs_main"),
                buffers: &[GpuVertex::desc()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &world_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_format,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Ok(Self {
            device,
            queue,
            color_format,
            adapter_meta,
            sky_pipeline,
            sky_uniform_buf,
            sky_bind_group,
            shadow_pipeline,
            shadow_uniform_buf,
            shadow_bind_group,
            shadow_view,
            world_pipeline,
            world_uniform_buf,
            world_uniform_bg,
            world_shadow_bg,
            depth_texture,
            depth_view,
            width,
            height,
            offscreen_tex: None,
        })
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        if width > 0 && height > 0 && (width != self.width || height != self.height) {
            self.width = width;
            self.height = height;
            self.depth_texture = create_depth_tex(
                &self.device,
                width,
                height,
                wgpu::TextureFormat::Depth32Float,
                "main_depth",
            );
            self.depth_view = self
                .depth_texture
                .create_view(&wgpu::TextureViewDescriptor::default());
        }
    }

    pub fn render_to_target(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        color_view: &wgpu::TextureView,
        scene: &GpuSceneData,
        pose: CameraPose,
        focus_yup: Vec3,
        lighting: &SkyLightingState,
    ) {
        let aspect = self.width as f32 / self.height.max(1) as f32;
        let view = pose.view_matrix();
        let proj = pose.proj_matrix(aspect);
        let vp = proj * view;
        let inv_vp = invert_mat4_approx(vp);

        let sun_dir = lighting.sun_dir_yup.normalized();
        let light_eye = focus_yup + sun_dir * 450.0;
        let light_up = if sun_dir.y.abs() > 0.95 { Vec3::Z } else { Vec3::Y };
        let light_view = Mat4::look_at_rh(light_eye, focus_yup, light_up);
        let light_proj = Mat4::orthographic_rh(-260.0, 260.0, -260.0, 260.0, 10.0, 1200.0);
        let light_vp = light_proj * light_view;

        self.queue.write_buffer(
            &self.sky_uniform_buf,
            0,
            bytemuck::bytes_of(&SkyUniforms {
                inv_view_proj: inv_vp.to_cols_array_2d(),
                sun_dir: [sun_dir.x, sun_dir.y, sun_dir.z, lighting.sun_elevation_deg],
                sun_color: [
                    lighting.sun_color[0],
                    lighting.sun_color[1],
                    lighting.sun_color[2],
                    lighting.sun_intensity,
                ],
                sky_zenith: [
                    lighting.sky_zenith[0],
                    lighting.sky_zenith[1],
                    lighting.sky_zenith[2],
                    lighting.cloud_coverage,
                ],
                sky_horizon: [
                    lighting.sky_horizon[0],
                    lighting.sky_horizon[1],
                    lighting.sky_horizon[2],
                    lighting.fog_density,
                ],
            }),
        );
        self.queue.write_buffer(
            &self.shadow_uniform_buf,
            0,
            bytemuck::bytes_of(&ShadowUniforms {
                light_view_proj: light_vp.to_cols_array_2d(),
            }),
        );
        self.queue.write_buffer(
            &self.world_uniform_buf,
            0,
            bytemuck::bytes_of(&SceneUniforms {
                view_proj: vp.to_cols_array_2d(),
                light_view_proj: light_vp.to_cols_array_2d(),
                eye_pos: [pose.eye_rebased_yup.x, pose.eye_rebased_yup.y, pose.eye_rebased_yup.z, 1.0],
                sun_dir: [sun_dir.x, sun_dir.y, sun_dir.z, 0.0],
                sun_color: [
                    lighting.sun_color[0],
                    lighting.sun_color[1],
                    lighting.sun_color[2],
                    lighting.sun_intensity,
                ],
                ambient_info: [
                    lighting.ambient_intensity,
                    lighting.fog_density,
                    if lighting.runway_lights_on { 1.0 } else { 0.0 },
                    lighting.rain_intensity,
                ],
                fog_color: [
                    lighting.sky_horizon[0],
                    lighting.sky_horizon[1],
                    lighting.sky_horizon[2],
                    1.0,
                ],
            }),
        );

        let world_vbuf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("world_vbuf"),
            contents: bytemuck::cast_slice(&scene.world_vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let world_ibuf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("world_ibuf"),
            contents: bytemuck::cast_slice(&scene.world_indices),
            usage: wgpu::BufferUsages::INDEX,
        });

        // Pass 1: Shadow depth pass
        if !scene.shadow_caster_indices.is_empty() {
            let caster_vbuf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("caster_vbuf"),
                contents: bytemuck::cast_slice(&scene.shadow_caster_vertices),
                usage: wgpu::BufferUsages::VERTEX,
            });
            let caster_ibuf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("caster_ibuf"),
                contents: bytemuck::cast_slice(&scene.shadow_caster_indices),
                usage: wgpu::BufferUsages::INDEX,
            });
            let mut sp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("shadow_pass"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            sp.set_pipeline(&self.shadow_pipeline);
            sp.set_bind_group(0, &self.shadow_bind_group, &[]);
            sp.set_vertex_buffer(0, caster_vbuf.slice(..));
            sp.set_index_buffer(caster_ibuf.slice(..), wgpu::IndexFormat::Uint32);
            sp.draw_indexed(0..scene.shadow_caster_indices.len() as u32, 0, 0..1);
        } else {
            let _sp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("shadow_clear"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
        }

        // Pass 2: Sky pass + 3D World pass
        {
            let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("main_world_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: color_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            rp.set_pipeline(&self.sky_pipeline);
            rp.set_bind_group(0, &self.sky_bind_group, &[]);
            rp.draw(0..3, 0..1);

            if !scene.world_indices.is_empty() {
                rp.set_pipeline(&self.world_pipeline);
                rp.set_bind_group(0, &self.world_uniform_bg, &[]);
                rp.set_bind_group(1, &self.world_shadow_bg, &[]);
                rp.set_vertex_buffer(0, world_vbuf.slice(..));
                rp.set_index_buffer(world_ibuf.slice(..), wgpu::IndexFormat::Uint32);
                rp.draw_indexed(0..scene.world_indices.len() as u32, 0, 0..1);
            }
        }
    }

    /// Renders a full hardware GPU frame offscreen and reads back RGBA pixels + SHA-256 checksum.
    pub fn render_offscreen_frame(
        &self,
        scene: &GpuSceneData,
        pose: CameraPose,
        focus_yup: Vec3,
        lighting: &SkyLightingState,
    ) -> Result<GpuFrameOutput, GpuRenderError> {
        let tex = self
            .offscreen_tex
            .as_ref()
            .ok_or_else(|| GpuRenderError::Io("renderer not created in offscreen mode".into()))?;
        let t0 = Instant::now();
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("offscreen_encoder"),
            });

        self.render_to_target(&mut encoder, &view, scene, pose, focus_yup, lighting);

        let bytes_per_pixel = 4u32;
        let unpadded_bpr = self.width * bytes_per_pixel;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let padded_bpr = unpadded_bpr.div_ceil(align) * align;

        let readback = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("offscreen_readback"),
            size: (padded_bpr * self.height) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_bpr),
                    rows_per_image: Some(self.height),
                },
            },
            wgpu::Extent3d {
                width: self.width,
                height: self.height,
                depth_or_array_layers: 1,
            },
        );

        self.queue.submit(Some(encoder.finish()));
        let slice = readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        self.device.poll(wgpu::Maintain::Wait);
        rx.recv()
            .map_err(|e| GpuRenderError::Io(e.to_string()))?
            .map_err(|e| GpuRenderError::Io(e.to_string()))?;

        let mapped = slice.get_mapped_range();
        let mut rgba = Vec::with_capacity((unpadded_bpr * self.height) as usize);
        for row in 0..self.height {
            let start = (row * padded_bpr) as usize;
            let end = start + unpadded_bpr as usize;
            rgba.extend_from_slice(&mapped[start..end]);
        }
        drop(mapped);
        readback.unmap();

        let digest = Sha256::digest(&rgba);
        let frame_sha256: String = digest.iter().map(|b| format!("{:02x}", b)).collect();

        Ok(GpuFrameOutput {
            width: self.width,
            height: self.height,
            adapter: self.adapter_meta.clone(),
            render_time_ms: t0.elapsed().as_secs_f64() * 1000.0,
            vertex_count: scene.world_vertices.len(),
            index_count: scene.world_indices.len(),
            frame_sha256,
            rgba,
        })
    }
}

fn create_depth_tex(
    device: &wgpu::Device,
    width: u32,
    height: u32,
    format: wgpu::TextureFormat,
    label: &str,
) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: width.max(1),
            height: height.max(1),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    })
}

fn invert_mat4_approx(m: Mat4) -> Mat4 {
    // Full 4x4 cofactor/adjugate inversion in f64 for exact unprojection in sky shader
    let a = m.cols;
    let mut s = [[0.0_f64; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            s[r][c] = a[c][r] as f64;
        }
    }
    let mut inv = [[0.0_f64; 4]; 4];
    inv[0][0] = s[1][1]*s[2][2]*s[3][3] - s[1][1]*s[2][3]*s[3][2] - s[2][1]*s[1][2]*s[3][3] + s[2][1]*s[1][3]*s[3][2] + s[3][1]*s[1][2]*s[2][3] - s[3][1]*s[1][3]*s[2][2];
    inv[1][0] = -s[1][0]*s[2][2]*s[3][3] + s[1][0]*s[2][3]*s[3][2] + s[2][0]*s[1][2]*s[3][3] - s[2][0]*s[1][3]*s[3][2] - s[3][0]*s[1][2]*s[2][3] + s[3][0]*s[1][3]*s[2][2];
    inv[2][0] = s[1][0]*s[2][1]*s[3][3] - s[1][0]*s[2][3]*s[3][1] - s[2][0]*s[1][1]*s[3][3] + s[2][0]*s[1][3]*s[3][1] + s[3][0]*s[1][1]*s[2][3] - s[3][0]*s[1][3]*s[2][1];
    inv[3][0] = -s[1][0]*s[2][1]*s[3][2] + s[1][0]*s[2][2]*s[3][1] + s[2][0]*s[1][1]*s[3][2] - s[2][0]*s[1][2]*s[3][1] - s[3][0]*s[1][1]*s[2][2] + s[3][0]*s[1][2]*s[2][1];
    inv[0][1] = -s[0][1]*s[2][2]*s[3][3] + s[0][1]*s[2][3]*s[3][2] + s[2][1]*s[0][2]*s[3][3] - s[2][1]*s[0][3]*s[3][2] - s[3][1]*s[0][2]*s[2][3] + s[3][1]*s[0][3]*s[2][2];
    inv[1][1] = s[0][0]*s[2][2]*s[3][3] - s[0][0]*s[2][3]*s[3][2] - s[2][0]*s[0][2]*s[3][3] + s[2][0]*s[0][3]*s[3][2] + s[3][0]*s[0][2]*s[2][3] - s[3][0]*s[0][3]*s[2][2];
    inv[2][1] = -s[0][0]*s[2][1]*s[3][3] + s[0][0]*s[2][3]*s[3][1] + s[2][0]*s[0][1]*s[3][3] - s[2][0]*s[0][3]*s[3][1] - s[3][0]*s[0][1]*s[2][3] + s[3][0]*s[0][3]*s[2][1];
    inv[3][1] = s[0][0]*s[2][1]*s[3][2] - s[0][0]*s[2][2]*s[3][1] - s[2][0]*s[0][1]*s[3][2] + s[2][0]*s[0][2]*s[3][1] + s[3][0]*s[0][1]*s[2][2] - s[3][0]*s[0][2]*s[2][1];
    inv[0][2] = s[0][1]*s[1][2]*s[3][3] - s[0][1]*s[1][3]*s[3][2] - s[1][1]*s[0][2]*s[3][3] + s[1][1]*s[0][3]*s[3][2] + s[3][1]*s[0][2]*s[1][3] - s[3][1]*s[0][3]*s[1][2];
    inv[1][2] = -s[0][0]*s[1][2]*s[3][3] + s[0][0]*s[1][3]*s[3][2] + s[1][0]*s[0][2]*s[3][3] - s[1][0]*s[0][3]*s[3][2] - s[3][0]*s[0][2]*s[1][3] + s[3][0]*s[0][3]*s[1][2];
    inv[2][2] = s[0][0]*s[1][1]*s[3][3] - s[0][0]*s[1][3]*s[3][1] - s[1][0]*s[0][1]*s[3][3] + s[1][0]*s[0][3]*s[3][1] + s[3][0]*s[0][1]*s[1][3] - s[3][0]*s[0][3]*s[1][1];
    inv[3][2] = -s[0][0]*s[1][1]*s[3][2] + s[0][0]*s[1][2]*s[3][1] + s[1][0]*s[0][1]*s[3][2] - s[1][0]*s[0][2]*s[3][1] - s[3][0]*s[0][1]*s[1][2] + s[3][0]*s[0][2]*s[1][1];
    inv[0][3] = -s[0][1]*s[1][2]*s[2][3] + s[0][1]*s[1][3]*s[2][2] + s[1][1]*s[0][2]*s[2][3] - s[1][1]*s[0][3]*s[2][2] - s[2][1]*s[0][2]*s[1][3] + s[2][1]*s[0][3]*s[1][2];
    inv[1][3] = s[0][0]*s[1][2]*s[2][3] - s[0][0]*s[1][3]*s[2][2] - s[1][0]*s[0][2]*s[2][3] + s[1][0]*s[0][3]*s[2][2] + s[2][0]*s[0][2]*s[1][3] - s[2][0]*s[0][3]*s[1][2];
    inv[2][3] = -s[0][0]*s[1][1]*s[2][3] + s[0][0]*s[1][3]*s[2][1] + s[1][0]*s[0][1]*s[2][3] - s[1][0]*s[0][3]*s[2][1] - s[2][0]*s[0][1]*s[1][3] + s[2][0]*s[0][3]*s[1][1];
    inv[3][3] = s[0][0]*s[1][1]*s[2][2] - s[0][0]*s[1][2]*s[2][1] - s[1][0]*s[0][1]*s[2][2] + s[1][0]*s[0][2]*s[2][1] + s[2][0]*s[0][1]*s[1][2] - s[2][0]*s[0][2]*s[1][1];

    let det = s[0][0] * inv[0][0] + s[0][1] * inv[1][0] + s[0][2] * inv[2][0] + s[0][3] * inv[3][0];
    if det.abs() < 1e-12 {
        return Mat4::IDENTITY;
    }
    let inv_det = 1.0 / det;
    let mut cols = [[0.0_f32; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            cols[c][r] = (inv[r][c] * inv_det) as f32;
        }
    }
    Mat4::from_cols(cols)
}
