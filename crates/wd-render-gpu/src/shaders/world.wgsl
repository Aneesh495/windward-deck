// Unified 3D world, terrain, runway/PAPI emissives, OSM buildings, and aircraft PBR-lite shader
// with 2048x2048 PCF shadow-map sampling and atmospheric distance fog.

struct SceneUniforms {
    view_proj: mat4x4<f32>,
    light_view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    sun_dir: vec4<f32>,
    sun_color: vec4<f32>,     // rgb, w = sun_intensity
    ambient_info: vec4<f32>,  // x = ambient_intensity, y = fog_density, z = lights_on (0/1), w = rain_intensity
    fog_color: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> u: SceneUniforms;

@group(1) @binding(0)
var shadow_map: texture_depth_2d;

@group(1) @binding(1)
var shadow_sampler: sampler_comparison;

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) mat_params: vec4<f32>, // x = metallic, y = roughness, z = emissive, w = receive_shadow
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) mat_params: vec4<f32>,
    @location(4) shadow_coord: vec3<f32>,
};

@vertex
fn vs_main(in: VertexIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = u.view_proj * vec4<f32>(in.position, 1.0);
    out.world_pos = in.position;
    out.normal = normalize(in.normal);
    out.color = in.color;
    out.mat_params = in.mat_params;

    let sc = u.light_view_proj * vec4<f32>(in.position, 1.0);
    let ndc = sc.xyz / max(sc.w, 0.0001);
    out.shadow_coord = vec3<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5, ndc.z);
    return out;
}

fn sample_shadow_pcf(sc: vec3<f32>, ndotl: f32) -> f32 {
    if sc.x < 0.01 || sc.x > 0.99 || sc.y < 0.01 || sc.y > 0.99 || sc.z < 0.0 || sc.z > 1.0 {
        return 1.0;
    }
    let bias = max(0.0008, 0.003 * (1.0 - ndotl));
    let texel = 1.0 / 2048.0;
    var sum = 0.0;
    for (var dy: i32 = -1; dy <= 1; dy = dy + 1) {
        for (var dx: i32 = -1; dx <= 1; dx = dx + 1) {
            let offset = vec2<f32>(f32(dx) * texel, f32(dy) * texel);
            sum += textureSampleCompare(shadow_map, shadow_sampler, sc.xy + offset, sc.z - bias);
        }
    }
    return sum / 9.0;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let n = normalize(in.normal);
    let l = normalize(u.sun_dir.xyz);
    let v = normalize(u.eye_pos.xyz - in.world_pos);
    let h = normalize(l + v);

    let ndotl = max(dot(n, l), 0.0);
    var shadow = 1.0;
    if in.mat_params.w > 0.5 && ndotl > 0.0 {
        shadow = sample_shadow_pcf(in.shadow_coord, ndotl);
    }

    let metallic = clamp(in.mat_params.x, 0.0, 1.0);
    let roughness = clamp(in.mat_params.y, 0.05, 1.0);
    let emissive = in.mat_params.z;

    let shininess = mix(96.0, 6.0, roughness);
    let spec_strength = mix(0.08, 0.75, metallic) + (1.0 - roughness) * 0.25;
    let spec = pow(max(dot(n, h), 0.0), shininess) * spec_strength * shadow;

    let hemi_amb = u.ambient_info.x * (0.75 + 0.25 * n.y);
    let direct = u.sun_color.rgb * (u.sun_color.w * ndotl * shadow);
    let lit = in.color.rgb * (vec3<f32>(hemi_amb) + direct)
            + u.sun_color.rgb * spec * u.sun_color.w
            + in.color.rgb * emissive;

    let dist = length(u.eye_pos.xyz - in.world_pos);
    let fog = clamp(1.0 - exp(-dist * u.ambient_info.y), 0.0, 0.94);
    let final_rgb = mix(lit, u.fog_color.rgb, fog);

    return vec4<f32>(final_rgb, in.color.a);
}
