# Walkthrough 02: Geodetic Scenery Streaming, Floating Origin Rebase, and Corridor Continuity

Large cross-country flights face two classic numerical hazards: floating-point jitter far from the world origin and terrain cracks across LOD tile boundaries. Windward Deck solves both in `crates/wd-math` and `crates/wd-scenery`.

## Architecture

1. **WGS84 Geodesy and Local Tangent Frames (`crates/wd-math/src/geo.rs`, `geodesy_ext.rs`)**:
   - `GeoPoint` converts smoothly between `(lat_deg, lon_deg, alt_m)` geodetic coordinates, Earth-Centered Earth-Fixed (ECEF), and North-East-Down (`DVec3`) coordinates with verified sub-millimeter roundtrip accuracy.
   - Orthodrome great-circle routes, rhumb-line courses, solar ephemeris angles, and Catmull-Rom altitude splines drive navigation, lighting, and scenery queries.
2. **Regional Terrain Synthesis and Airport Alignment (`crates/wd-scenery/src/airports.rs`, `terrain.rs`)**:
   - Nine airports across six distinct North American biomes (`KPAE`, `WN42`, `KSQL`, `KASE`, `CO88`, `KACK`, `KSEZ`, `PAJN`, `AK91`) flatten runway polygons and blended shoulders seamlessly onto FAA NASR field elevations (`max_runway_elev_error_m < 0.05 m`).
   - Props (`windsock`, rotating airport beacons, hangars, fuel tanks, helipads, trees) and marine environments (`ocean_and_tides.rs` Beaufort swell + semi-diurnal lunar tide + coastal barge helipads) query the unified `SceneryWorld`.
3. **LRU Tile Streaming and Seamless Stitch (`crates/wd-scenery/src/streaming.rs`)**:
   - `TerrainStreamer` preloads and evicts heightfield tiles according to `StreamingBudget`. Shared tile border vertices sample the identical continuous heightfield function so adjacent LOD patches maintain seam discontinuities strictly `< 0.05 m`, while unloaded regions degrade gracefully to regional datum/synthetic elevation without panics.
4. **Floating Render Origin Rebase (`wd-math::RebaseFrame` + `TerrainStreamer`)**:
   - As aircraft range grows past the rebase hysteresis threshold, `RebaseFrame` shifts rendering coordinates independently from physics NED state (`rebase_count >= 1` verified in G04), converting NED coordinates to Y-up (`to_render_yup`) cleanly for both `wd-render-soft` and `wd-render-gpu`.
5. **Cross-Country Continuity (`crates/wd-scenery/src/corridor.rs`)**:
   - `CorridorWorld` stitches consecutive regional airport frames and airspace shelves (`AirspaceClass::ClassB` through `RestrictedTraining`) across >150 km continuous flight corridors while checking elevation continuity at sector handoffs.
