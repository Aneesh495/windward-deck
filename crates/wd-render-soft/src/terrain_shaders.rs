//! Pure-CPU biome reflectance, water Fresnel specular tint, runway stripe decals,
//! and cloud deck ground-shadow helpers for `wd-render-soft`.

use wd_math::Vec3;
use wd_scenery::{BiomeKind, SkyLightingState};

/// Applies physical biome BRDF / water Fresnel specular response and soft cloud-patch shadow modulation.
pub fn shade_terrain_fragment_soft(
    biome: BiomeKind,
    world_pos: Vec3,
    normal: Vec3,
    eye_pos: Vec3,
    lighting: &SkyLightingState,
) -> [u8; 4] {
    let base = biome.base_rgb();
    let ndotl = normal.dot(lighting.sun_dir_yup).max(0.0);

    // Subtle procedural noise micro-texture breaking up tile uniformity
    let tex_var = ((world_pos.x * 0.04).sin() * (world_pos.z * 0.04).cos()) * 0.035;
    let r_base = (base[0] + tex_var).clamp(0.0, 1.0);
    let g_base = (base[1] + tex_var).clamp(0.0, 1.0);
    let b_base = (base[2] + tex_var).clamp(0.0, 1.0);

    // Cloud shadow dappling on sunlit terrain when cloud coverage > 0.2
    let shadow_factor = if lighting.cloud_coverage > 0.2 {
        let wave = ((world_pos.x * 0.0014).sin() * (world_pos.z * 0.0011).cos() + 1.0) * 0.5;
        1.0 - (lighting.cloud_coverage * 0.32 * wave)
    } else {
        1.0
    };

    // Specular glints on Water and GlacierSnow surfaces
    let mut spec = 0.0_f32;
    if matches!(biome, BiomeKind::Water | BiomeKind::GlacierSnow) && ndotl > 0.01 {
        let view_dir = (eye_pos - world_pos).normalized();
        let half_vec = (lighting.sun_dir_yup + view_dir).normalized();
        let power = if biome == BiomeKind::Water { 42.0 } else { 14.0 };
        let fres = normal.dot(half_vec).max(0.0).powf(power);
        spec = fres * lighting.sun_intensity * shadow_factor * 0.55;
    }

    let sun_lit = lighting.sun_intensity * ndotl * shadow_factor;
    let amb = lighting.ambient_intensity;
    let lit = [
        r_base * (amb + sun_lit * lighting.sun_color[0]) + spec,
        g_base * (amb + sun_lit * lighting.sun_color[1]) + spec,
        b_base * (amb + sun_lit * lighting.sun_color[2]) + spec * 0.95,
    ];

    let dist = (world_pos - eye_pos).length();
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
