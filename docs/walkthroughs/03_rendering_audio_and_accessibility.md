# Walkthrough 03: Dual Rendering Pipelines, Procedural Audio, and Cockpit Accessibility

Windward Deck separates simulation correctness from graphics backend availability so CI verification, CPU software reference checks, and Apple Metal / Vulkan desktop sessions share identical world geometry and cockpit instrumentation data.

## Rendering and Audio Architecture

1. **Unified Scene Graph Assembly (`crates/wd-render-gpu/src/scene.rs`)**:
   - `build_scene_buffers_with_wind` ingests streamed `TerrainTile` meshes, `GltfAsset` procedural 3D airframes (`airframe_mesh.rs`), animated control surfaces/propellers/rotors, runway centerlines and markings (`runway_markings_and_traffic.rs`), terminal architecture (`terrain_details.rs`), airport PAPI/ALS lights and sky stars (`world_lighting.rs`), and dynamic rain streaks / rotor groundwash dust rings / wingtip vortices (`wet_weather_and_particles.rs`).
2. **Hardware wgpu Renderer (`crates/wd-render-gpu/src/renderer.rs`, `shaders/`)**:
   - Pass 1 renders a `2048x2048` directional shadow depth map (`shadow.wgsl`).
   - Pass 2 renders atmospheric Rayleigh/Mie sky scattering (`sky.wgsl`) followed by PCF shadow-filtered world and 3D cockpit geometry (`world.wgsl`) either to an interactive `winit` desktop window or headless offscreen PNG readback (`GpuRenderer::render_scene_offscreen`).
3. **Deterministic CPU Software Reference (`crates/wd-render-soft/src/raster.rs`, `shaders_and_particles.rs`, `cockpit_2d.rs`)**:
   - Runs a self-contained Z-buffered triangle rasterizer with horizon cloud bands, directional rain streaks, rotor dust bands, solar glint, and bitmap 5x7 HUD + glareshield PFD/VSI overlays, yielding reproducible RGBA digests across headless Linux/macOS environments.
4. **Cockpit Instrumentation and Accessibility (`crates/wd-cockpit/`)**:
   - `CockpitInstruments`, `AvionicsSuite` (flight director + V-speed bugs), `CasManager`, `EngineSystemPage`, `scan_forward_taws_radar` (VSD & 6-ring TAWS scan), and `AccessibilitySettings` (high-contrast & deuteranopia/protanopia/tritanopia color-safe HUD palettes, scale multiplier, reduced motion) update every step.
5. **Procedural DSP Audio (`crates/wd-audio/`)**:
   - Synthesizes piston/turboprop/turbofan/rotor harmonics, blade-slap impulses, tire touchdown chirps (`ProceduralAudioEngine`), ambient aerodynamic slipstream + rain transients + flap/gear actuator motors (`AmbientCockpitDsp`), and GPWS/TCAS/low-rotor/Morse ident chimes (`cockpit_voices.rs`) directly to PCM WAV buffers.
