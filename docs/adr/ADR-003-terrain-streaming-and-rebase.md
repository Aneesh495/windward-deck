# ADR-003: Multiresolution Quadtree Tile Streaming and Floating World-Origin Rebase

- Status: Accepted
- Date: 2026-12-22
- Context: Aircraft traverse tens to hundreds of kilometers across high-relief regions (`KASE` Aspen at 7,820 ft, `PAJN` Juneau fjord, `KSEZ` Sedona mesa). Sending raw world coordinates directly to single-precision GPU vertex buffers causes Z-fighting and geometry jitter past roughly 4 km from datum, while unbounded terrain caching breaks desktop memory budgets.
- Decision: Store physics state in double-precision NED meters (`DVec3`) anchored to the airport local tangent frame, and rebase GPU vertex/camera transforms through `RebaseFrame` (`DEFAULT_REBASE_CELL_M = 4096.0`) whenever aircraft displacement exceeds `0.75 * cell_size`. Stream terrain in a quadtree (`LOD 1..3`, 25x25 vertices per tile) managed by an LRU cache capped by both tile count (`max_cached_tiles`) and byte footprint (`max_cache_bytes`), with per-update tile build caps (`max_tile_builds_per_update`) and deterministic elevation fallback for unloaded regions.
- Consequences:
  - Positive: Vertex positions submitted to shaders remain within `[-4096, +4096]` meters, seam elevations across adjacent equal-LOD tiles match to `0.0 m`, and streaming stays inside strict memory budgets.
  - Negative: Moving faster than the per-frame build cap temporarily falls back to coarser cached parent LODs or fallback synthesis until the async/budgeted build queue catches up.
