//! Native desktop winit + wgpu + egui + gilrs simulator window and operator automation runner.

use crate::hud::draw_cockpit_hud;
use crate::panels::UiPanelState;
use crate::session::SimulatorSession;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;
use wd_aircraft::ShippedAircraftId;
use wd_controls::ControlAxis;
use wd_scenery::{TimeOfDayPreset, WeatherPreset};
use wd_sim::SimProfile;
use winit::application::ApplicationHandler;
use winit::dpi::LogicalSize;
use winit::event::{ElementState, MouseButton, WindowEvent};
use winit::event_loop::{ActiveEventLoop, EventLoop};
use winit::keyboard::{KeyCode, PhysicalKey};
use winit::window::{Window, WindowId};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DesktopLaunchConfig {
    pub aircraft_id: ShippedAircraftId,
    pub airport_icao: String,
    pub profile: SimProfile,
    pub weather: WeatherPreset,
    pub time_of_day: TimeOfDayPreset,
    pub spawn_on_parking_stand: bool,
    pub mission_id: Option<String>,
    pub auto_demo: bool,
    pub capture_frames_dir: Option<PathBuf>,
    pub max_frames: Option<u64>,
}

impl Default for DesktopLaunchConfig {
    fn default() -> Self {
        Self {
            aircraft_id: ShippedAircraftId::Wd172Skycrest,
            airport_icao: "KPAE".into(),
            profile: SimProfile::Assisted,
            weather: WeatherPreset::ScatteredClouds,
            time_of_day: TimeOfDayPreset::GoldenHour,
            spawn_on_parking_stand: true,
            mission_id: None,
            auto_demo: false,
            capture_frames_dir: None,
            max_frames: None,
        }
    }
}

pub fn launch_desktop_app(config: DesktopLaunchConfig) -> Result<(), String> {
    let mut session = SimulatorSession::new(
        config.aircraft_id,
        &config.airport_icao,
        config.profile,
        config.weather,
        config.time_of_day,
        config.spawn_on_parking_stand,
    )?;
    if let Some(mid) = &config.mission_id {
        session.load_mission(mid)?;
    }
    session.auto_pilot_assist = config.auto_demo;

    let event_loop = EventLoop::new().map_err(|e| e.to_string())?;
    let mut app = DesktopAppState::new(session, config);
    event_loop.run_app(&mut app).map_err(|e| e.to_string())
}

struct GpuSurfaceBundle {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    gpu: wd_render_gpu::GpuRenderer,
    egui_ctx: egui::Context,
    egui_state: egui_winit::State,
    egui_renderer: egui_wgpu::Renderer,
}

struct DesktopAppState {
    session: SimulatorSession,
    panels: UiPanelState,
    launch_cfg: DesktopLaunchConfig,
    bundle: Option<GpuSurfaceBundle>,
    pressed_keys: HashSet<KeyCode>,
    right_mouse_held: bool,
    last_cursor: Option<(f64, f64)>,
    last_frame_time: Instant,
    gilrs: Option<gilrs::Gilrs>,
    active_gamepad: Option<gilrs::GamepadId>,
}

impl DesktopAppState {
    fn new(session: SimulatorSession, launch_cfg: DesktopLaunchConfig) -> Self {
        let panels = UiPanelState::init_from_session(&session);
        let gilrs = gilrs::Gilrs::new().ok();
        Self {
            session,
            panels,
            launch_cfg,
            bundle: None,
            pressed_keys: HashSet::new(),
            right_mouse_held: false,
            last_cursor: None,
            last_frame_time: Instant::now(),
            gilrs,
            active_gamepad: None,
        }
    }

    fn apply_keyboard_and_hotas_controls(&mut self, dt: f64) {
        if !self.session.auto_pilot_assist {
            // Keyboard flight stick & throttle rates
            let mut roll_cmd = 0.0_f64;
            let mut pitch_cmd = 0.0_f64;
            let mut yaw_cmd = 0.0_f64;
            if self.pressed_keys.contains(&KeyCode::KeyA) || self.pressed_keys.contains(&KeyCode::ArrowLeft) {
                roll_cmd -= 0.75;
            }
            if self.pressed_keys.contains(&KeyCode::KeyD) || self.pressed_keys.contains(&KeyCode::ArrowRight) {
                roll_cmd += 0.75;
            }
            if self.pressed_keys.contains(&KeyCode::KeyS) || self.pressed_keys.contains(&KeyCode::ArrowDown) {
                pitch_cmd += 0.70; // pull aft -> nose up
            }
            if self.pressed_keys.contains(&KeyCode::KeyW) || self.pressed_keys.contains(&KeyCode::ArrowUp) {
                pitch_cmd -= 0.70; // push fwd -> nose down
            }
            if self.pressed_keys.contains(&KeyCode::KeyQ) {
                yaw_cmd -= 0.65;
            }
            if self.pressed_keys.contains(&KeyCode::KeyE) {
                yaw_cmd += 0.65;
            }
            if self.pressed_keys.contains(&KeyCode::Equal) || self.pressed_keys.contains(&KeyCode::KeyR) {
                self.session.inputs.throttle = (self.session.inputs.throttle + 0.45 * dt).clamp(-0.3, 1.0);
                self.session.inputs.collective = (self.session.inputs.collective + 0.45 * dt).clamp(0.0, 1.0);
            }
            if self.pressed_keys.contains(&KeyCode::Minus) || self.pressed_keys.contains(&KeyCode::KeyF) {
                self.session.inputs.throttle = (self.session.inputs.throttle - 0.45 * dt).clamp(-0.3, 1.0);
                self.session.inputs.collective = (self.session.inputs.collective - 0.45 * dt).clamp(0.0, 1.0);
            }
            let braking = self.pressed_keys.contains(&KeyCode::Space) || self.pressed_keys.contains(&KeyCode::KeyB);
            self.session.inputs.brake_left = if braking { 1.0 } else { 0.0 };
            self.session.inputs.brake_right = if braking { 1.0 } else { 0.0 };

            // Poll gilrs HOTAS / gamepad if connected
            let mut has_gamepad_axis = false;
            if let Some(g) = &mut self.gilrs {
                while let Some(ev) = g.next_event() {
                    self.active_gamepad = Some(ev.id);
                    if let gilrs::EventType::Disconnected = ev.event {
                        self.active_gamepad = None;
                        self.session.controller_health.mark_disconnected();
                    }
                }
                if let Some(id) = self.active_gamepad {
                    let gp = g.gamepad(id);
                    if gp.is_connected() {
                        has_gamepad_axis = true;
                        self.session.controller_health.mark_connected(gp.name());
                        let mut raw = BTreeMap::new();
                        raw.insert(ControlAxis::Roll, gp.value(gilrs::Axis::LeftStickX) as f64);
                        raw.insert(ControlAxis::Pitch, gp.value(gilrs::Axis::LeftStickY) as f64);
                        raw.insert(ControlAxis::Yaw, gp.value(gilrs::Axis::RightStickX) as f64);
                        self.session.ingest_hotas_axes(true, &raw);
                    }
                }
            }
            if !has_gamepad_axis {
                self.session.inputs.aileron = roll_cmd;
                self.session.inputs.elevator = pitch_cmd;
                self.session.inputs.rudder = yaw_cmd;
            }
        }
    }
}

impl ApplicationHandler for DesktopAppState {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.bundle.is_some() {
            return;
        }
        let attrs = Window::default_attributes()
            .with_title("Windward Deck - 3D Civilian Flight Simulator")
            .with_inner_size(LogicalSize::new(1280.0, 760.0));
        let window = Arc::new(event_loop.create_window(attrs).expect("create desktop window"));
        let size = window.inner_size();

        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor::default());
        let surface = instance.create_surface(window.clone()).expect("create wgpu surface");
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            force_fallback_adapter: false,
        }))
        .expect("request compatible wgpu adapter");

        let caps = surface.get_capabilities(&adapter);
        let format = caps
            .formats
            .iter()
            .copied()
            .find(|f| f.is_srgb())
            .unwrap_or(caps.formats[0]);
        let config = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format,
            width: size.width.max(1),
            height: size.height.max(1),
            present_mode: wgpu::PresentMode::AutoVsync,
            alpha_mode: caps.alpha_modes[0],
            view_formats: vec![],
            desired_maximum_frame_latency: 2,
        };
        let gpu = wd_render_gpu::GpuRenderer::from_adapter(&adapter, format, config.width, config.height)
            .expect("initialize GpuRenderer");
        surface.configure(&gpu.device, &config);

        let egui_ctx = egui::Context::default();
        let egui_state = egui_winit::State::new(
            egui_ctx.clone(),
            egui::ViewportId::ROOT,
            &window,
            Some(window.scale_factor() as f32),
            None,
            None,
        );
        let egui_renderer = egui_wgpu::Renderer::new(&gpu.device, format, None, 1, false);

        self.bundle = Some(GpuSurfaceBundle {
            window,
            surface,
            config,
            gpu,
            egui_ctx,
            egui_state,
            egui_renderer,
        });
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        let Some(bundle) = &mut self.bundle else {
            return;
        };
        let resp = bundle.egui_state.on_window_event(&bundle.window, &event);
        if resp.consumed {
            bundle.window.request_redraw();
            return;
        }

        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(new_size) => {
                if new_size.width > 0 && new_size.height > 0 {
                    bundle.config.width = new_size.width;
                    bundle.config.height = new_size.height;
                    bundle.surface.configure(&bundle.gpu.device, &bundle.config);
                    bundle.gpu.resize(new_size.width, new_size.height);
                }
            }
            WindowEvent::MouseInput { button: MouseButton::Right, state, .. } => {
                self.right_mouse_held = state == ElementState::Pressed;
                self.session.head_look.free_look_active = self.right_mouse_held;
            }
            WindowEvent::CursorMoved { position, .. } => {
                if let Some((lx, ly)) = self.last_cursor {
                    if self.right_mouse_held {
                        let dx = position.x - lx;
                        let dy = position.y - ly;
                        self.session.head_look.apply_mouse_delta(dx, dy, 0.004);
                    }
                }
                self.last_cursor = Some((position.x, position.y));
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(code) = event.physical_key {
                    match event.state {
                        ElementState::Pressed => {
                            self.pressed_keys.insert(code);
                            match code {
                                KeyCode::KeyC => self.session.camera.mode = self.session.camera.mode.next(),
                                KeyCode::KeyG => self.session.inputs.gear_down = !self.session.inputs.gear_down,
                                KeyCode::BracketRight => {
                                    self.session.inputs.flaps = (self.session.inputs.flaps + 0.34).min(1.0);
                                }
                                KeyCode::BracketLeft => {
                                    self.session.inputs.flaps = (self.session.inputs.flaps - 0.34).max(0.0);
                                }
                                KeyCode::KeyP => self.session.paused = !self.session.paused,
                                KeyCode::Backspace => self.session.head_look.reset(),
                                _ => {}
                            }
                        }
                        ElementState::Released => {
                            self.pressed_keys.remove(&code);
                        }
                    }
                }
            }
            WindowEvent::RedrawRequested => {
                let now = Instant::now();
                let dt = (now - self.last_frame_time).as_secs_f64().clamp(0.001, 0.05);
                self.last_frame_time = now;

                self.apply_keyboard_and_hotas_controls(dt);
                self.session.tick_frame(dt);

                let t_render = Instant::now();
                let (scene, pose, focus_yup) = self.session.build_gpu_scene(dt);

                let bundle = self.bundle.as_mut().unwrap();
                let output = match bundle.surface.get_current_texture() {
                    Ok(tex) => tex,
                    Err(_) => {
                        bundle.surface.configure(&bundle.gpu.device, &bundle.config);
                        return;
                    }
                };
                let view = output.texture.create_view(&wgpu::TextureViewDescriptor::default());
                let mut encoder = bundle.gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                    label: Some("desktop_frame"),
                });

                bundle.gpu.render_to_target(
                    &mut encoder,
                    &view,
                    &scene,
                    pose,
                    focus_yup,
                    &self.session.lighting,
                );

                // Render egui HUD + Panels on top of the 3D frame
                let raw_input = bundle.egui_state.take_egui_input(&bundle.window);
                let full_output = bundle.egui_ctx.run(raw_input, |ctx| {
                    draw_cockpit_hud(ctx, &self.session);
                    self.panels.draw_ui(ctx, &mut self.session);
                });
                bundle.egui_state.handle_platform_output(&bundle.window, full_output.platform_output);
                let tris = bundle.egui_ctx.tessellate(full_output.shapes, full_output.pixels_per_point);
                let screen_desc = egui_wgpu::ScreenDescriptor {
                    size_in_pixels: [bundle.config.width, bundle.config.height],
                    pixels_per_point: full_output.pixels_per_point,
                };
                for (id, delta) in &full_output.textures_delta.set {
                    bundle.egui_renderer.update_texture(&bundle.gpu.device, &bundle.gpu.queue, *id, delta);
                }
                bundle.egui_renderer.update_buffers(
                    &bundle.gpu.device,
                    &bundle.gpu.queue,
                    &mut encoder,
                    &tris,
                    &screen_desc,
                );
                {
                    let rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("egui_overlay_pass"),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: &view,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Load,
                                store: wgpu::StoreOp::Store,
                            },
                        })],
                        depth_stencil_attachment: None,
                        timestamp_writes: None,
                        occlusion_query_set: None,
                    });
                    let mut rp_static = rp.forget_lifetime();
                    bundle.egui_renderer.render(&mut rp_static, &tris, &screen_desc);
                }
                for id in &full_output.textures_delta.free {
                    bundle.egui_renderer.free_texture(id);
                }

                bundle.gpu.queue.submit(Some(encoder.finish()));
                output.present();

                let render_ms = t_render.elapsed().as_secs_f64() * 1000.0;
                self.session.pacing.last_render_ms = render_ms;
                self.session.pacing.worst_render_ms = self.session.pacing.worst_render_ms.max(render_ms);
                self.session.pacing.total_frames += 1;

                if let Some(max_f) = self.launch_cfg.max_frames {
                    if self.session.pacing.total_frames >= max_f {
                        event_loop.exit();
                    }
                }
                bundle.window.request_redraw();
            }
            _ => {}
        }
    }
}
