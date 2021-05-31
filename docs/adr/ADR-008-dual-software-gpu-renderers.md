# ADR-008: Dual CPU Software Reference and Hardware wgpu 3D Rendering Pipelines

- Status: Accepted
- Date: 2026-12-22
- Context: Acceptance gate G05 requires separating software rendering reference frames, actual hardware GPU frames, and headless simulation counts without duplicating domain logic.
- Decision: Implement two distinct renderers consuming the same `SceneryWorld`, `TerrainTile` stream, `GltfAsset` aircraft meshes, `CockpitInstruments`, and `SkyLightingState`:
  1. `wd-render-soft`: Pure-CPU Z-buffered triangle rasterizer and 5x7 bitmap HUD producing deterministic RGBA frames and SHA-256 digests without any GPU driver dependency.
  2. `wd-render-gpu`: Real hardware `wgpu` 24.0 renderer (Metal on Apple Silicon, Vulkan/GL on Linux/Windows) executing a 2048x2048 directional shadow pass, an atmospheric Rayleigh/Mie sky dome pass, and a PCF shadow-sampled world pass, supporting both live desktop swapchain surfaces and offscreen GPU texture readback to PNG.
- Consequences:
  - Positive: Hardware GPU performance and visual quality are tested on actual Metal/Vulkan devices while headless CI and software reference checks remain fully reproducible.
  - Negative: Scene feature additions (such as new runway lighting cues) must be reflected in both `wd-render-gpu/src/scene.rs` and `wd-render-soft/src/raster.rs`.
