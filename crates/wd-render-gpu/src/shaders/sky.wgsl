// Atmospheric sky dome, solar disc, horizon scattering, and night starfield shader.

struct SkyUniforms {
    inv_view_proj: mat4x4<f32>,
    sun_dir: vec4<f32>,      // xyz = normalized sun dir, w = sun_elevation_deg
    sun_color: vec4<f32>,    // rgb = sun color, w = sun_intensity
    sky_zenith: vec4<f32>,   // rgb = zenith, w = cloud_coverage
    sky_horizon: vec4<f32>,  // rgb = horizon, w = fog_density
};

@group(0) @binding(0)
var<uniform> sky: SkyUniforms;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -3.0),
        vec2<f32>(3.0, 1.0),
        vec2<f32>(-1.0, 1.0)
    );
    let p = positions[vid];
    var out: VsOut;
    out.pos = vec4<f32>(p, 0.9999, 1.0);
    out.ndc = p;
    return out;
}

fn hash_star(p: vec3<f32>) -> f32 {
    let q = fract(p * vec3<f32>(443.897, 441.423, 437.195));
    let d = dot(q, q.yzx + 19.19);
    return fract((q.x + q.y) * d);
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let far_clip = sky.inv_view_proj * vec4<f32>(in.ndc, 1.0, 1.0);
    let near_clip = sky.inv_view_proj * vec4<f32>(in.ndc, 0.0, 1.0);
    let dir = normalize(far_clip.xyz / far_clip.w - near_clip.xyz / near_clip.w);

    let elev = clamp(dir.y, 0.0, 1.0);
    let grad = pow(elev, 0.58);
    var col = mix(sky.sky_horizon.rgb, sky.sky_zenith.rgb, grad);

    // Below horizon blend to haze
    if dir.y < 0.0 {
        col = mix(sky.sky_horizon.rgb, sky.sky_horizon.rgb * 0.55, clamp(-dir.y * 4.0, 0.0, 1.0));
    }

    // Mie solar corona & crisp sun disc
    let sun_dot = max(dot(dir, normalize(sky.sun_dir.xyz)), 0.0);
    let halo = pow(sun_dot, 12.0) * 0.35 * sky.sun_color.w;
    let disc = smoothstep(0.99935, 0.99975, sun_dot) * 2.4 * sky.sun_color.w;
    col += sky.sun_color.rgb * (halo + disc);

    // Subtle procedural high-altitude cloud streaks
    if dir.y > 0.02 && sky.sky_zenith.w > 0.05 {
        let uv = dir.xz / (dir.y + 0.14);
        let wave = 0.5 + 0.5 * sin(uv.x * 1.4 + sin(uv.y * 1.9)) * cos(uv.y * 1.3);
        let cloud_mask = smoothstep(1.0 - sky.sky_zenith.w * 0.85, 0.95, wave) * smoothstep(0.02, 0.25, dir.y);
        let cloud_lit = mix(sky.sky_horizon.rgb * 0.85, vec3<f32>(0.96, 0.97, 0.99) * max(sky.sun_color.w, 0.22), 0.72);
        col = mix(col, cloud_lit, cloud_mask * 0.55);
    }

    // Night starfield when sun is below horizon
    if sky.sun_dir.w < -2.0 && dir.y > 0.05 {
        let night_amt = clamp((-sky.sun_dir.w - 2.0) / 10.0, 0.0, 1.0) * (1.0 - sky.sky_zenith.w);
        let cell = floor(dir * 260.0);
        let s = hash_star(cell);
        if s > 0.9965 {
            col += vec3<f32>(0.85, 0.90, 1.0) * night_amt * ((s - 0.9965) * 260.0);
        }
    }

    return vec4<f32>(col, 1.0);
}
