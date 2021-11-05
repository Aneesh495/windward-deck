# Performance Benchmarks and Hardware Profiles

Windward Deck tracks headless simulation throughput, CPU software rasterization latency, hardware GPU offscreen render frame time, and tile streaming allocation bounds separately (Gate G05) in `crates/wd-verify/src/benchmarks.rs` and `crates/wd-scenery/src/corridor.rs`.

## Published Hardware Profiles

Defined programmatically in `HardwareSpecRecommendation::published_profiles()` (`crates/wd-scenery/src/corridor.rs`):

| Tier | Target FPS | Sim Step | Resolution | Shadow Map | Tile Cache | View Radius | CPU | GPU | Min RAM |
|---|---|---|---|---|---|---|---|---|---|
| `minimum_cpu_soft_or_entry_gpu` | 30 fps | 120 Hz | 1280x720 | 1024 px | 48 tiles | 14,000 m | 4-core x86_64/ARM64 >= 2.4 GHz (SSE2 / NEON) | Integrated GPU with Vulkan 1.2 / Metal 2, or CPU `wd-render-soft` fallback | 8 GB |
| `preferred_hardware_gpu` | 60 fps | 120 Hz | 1920x1080 | 2048 px | 96 tiles | 24,000 m | 6+ core Apple M1/M2+ or Ryzen 5 / Core i5 >= 3.2 GHz | Discrete/Unified GPU (Apple Silicon Metal / Vulkan 1.3 >= 4 GB VRAM) | 16 GB |

## Separating Timing Domains

`windward acceptance` (`wd-verify::benchmarks::run_benchmark_suite`) executes four isolated measurements:
1. **Headless 120 Hz Simulation (`HeadlessSimBenchResult`)**: Measures raw rigid-body RK4 step throughput cleanly without rendering overhead (`steps_per_sec`, `realtime_factor`, `ms_per_step`).
2. **CPU Software Reference (`SoftRenderBenchResult`)**: Renders deterministic offscreen frames through `SoftwareRenderer` and records `mean_frame_ms`, `worst_frame_ms`, and `last_triangle_count`.
3. **Hardware GPU Renderer (`GpuRenderBenchResult`)**: Queries the native `wgpu` Metal/Vulkan adapter (`adapter_name`, `backend`, `device_type`), renders shadow + sky + world passes, and reports mean/worst frame times and vertex counts. On headless nodes without a GPU driver, `available=false` is reported cleanly without crashing verification.
4. **Scenery Streaming Allocation (`SceneryStreamingBenchResult`)**: Profiles tile preload/eviction sweeps across a multi-kilometer trajectory within `StreamingBudget`.

Re-run fresh benchmarks on your host machine with:
```bash
./target/release/windward acceptance --out-dir evidence/acceptance
cat evidence/acceptance/acceptance_summary.md
```
