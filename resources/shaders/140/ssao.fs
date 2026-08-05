#version 140

// Settled-frame toolpath post effects. Preview passes the completed SDF color
// and depth textures, so screen-space rays see the actual raymarched bead
// surfaces rather than the conservative diamond proxy geometry.

uniform sampler2D color_texture;
uniform sampler2D depth_texture;
uniform vec2 inv_tex_size;
uniform float z_near;
uniform float z_far;
uniform int ao_enabled;
uniform float radius_min_px;
uniform float radius_max_px;
uniform float depth_threshold_min;
uniform float depth_threshold_max;
uniform float ao_intensity;
uniform float falloff_power;
uniform float normal_min;
uniform float normal_max;
uniform float normal_rejection;
uniform float side_floor;
uniform float up_floor;
uniform float up_brightness_boost;
uniform int skip_bed_plane;
uniform mat4 inverse_view_projection_matrix;
uniform vec3 camera_position_world;

in vec2 tex_coord;
out vec4 frag_color;

float linearize_depth(float depth)
{
    float z = depth * 2.0 - 1.0;
    return (2.0 * z_near * z_far) / (z_far + z_near - z * (z_far - z_near));
}

vec3 world_from_depth(vec2 uv, float depth)
{
    vec4 h = inverse_view_projection_matrix * vec4(uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
    return h.xyz / max(abs(h.w), 1e-7) * sign(h.w);
}

vec3 depth_normal(vec2 uv, float center_depth, vec3 center_world)
{
    vec2 uv_l = clamp(uv - vec2(inv_tex_size.x, 0.0), vec2(0.0), vec2(1.0));
    vec2 uv_r = clamp(uv + vec2(inv_tex_size.x, 0.0), vec2(0.0), vec2(1.0));
    vec2 uv_d = clamp(uv - vec2(0.0, inv_tex_size.y), vec2(0.0), vec2(1.0));
    vec2 uv_u = clamp(uv + vec2(0.0, inv_tex_size.y), vec2(0.0), vec2(1.0));
    float dl = texture(depth_texture, uv_l).r;
    float dr = texture(depth_texture, uv_r).r;
    float dd = texture(depth_texture, uv_d).r;
    float du = texture(depth_texture, uv_u).r;
    vec3 tx = abs(dl - center_depth) < abs(dr - center_depth)
        ? center_world - world_from_depth(uv_l, dl)
        : world_from_depth(uv_r, dr) - center_world;
    vec3 ty = abs(dd - center_depth) < abs(du - center_depth)
        ? center_world - world_from_depth(uv_d, dd)
        : world_from_depth(uv_u, du) - center_world;
    vec3 n = normalize(cross(tx, ty));
    vec3 to_camera = normalize(camera_position_world - center_world);
    return dot(n, to_camera) < 0.0 ? -n : n;
}

float ambient_occlusion(vec2 uv, float center_depth, vec3 normal_center)
{
    if (ao_enabled == 0)
        return 1.0;

    float center_linear = linearize_depth(center_depth);
    float up_factor = clamp(normal_center.z * 1.5, 0.0, 1.0);
    int radius = max(1, int(round(mix(radius_min_px, radius_max_px,
                                      clamp(center_linear / z_far, 0.0, 1.0)))));
    const ivec2 offsets[12] = ivec2[](
        ivec2(1, 0),  ivec2(-1, 0), ivec2(0, 1),  ivec2(0, -1),
        ivec2(1, 1),  ivec2(-1, 1), ivec2(1, -1), ivec2(-1, -1),
        ivec2(2, 0),  ivec2(-2, 0), ivec2(0, 2),  ivec2(0, -2)
    );
    ivec2 size = textureSize(depth_texture, 0);
    ivec2 center_pixel = ivec2(gl_FragCoord.xy);
    float occlusion = 0.0;
    int valid_samples = 0;
    for (int i = 0; i < 12; ++i) {
        ivec2 sample_pixel = center_pixel + offsets[i] * radius;
        if (sample_pixel.x < 0 || sample_pixel.y < 0 ||
            sample_pixel.x >= size.x || sample_pixel.y >= size.y)
            continue;
        float sample_linear = linearize_depth(texelFetch(depth_texture, sample_pixel, 0).r);
        float depth_diff = center_linear - sample_linear;
        float contribution = 0.0;
        if (depth_diff > depth_threshold_min) {
            contribution = clamp((depth_diff - depth_threshold_min) /
                                 max(depth_threshold_max - depth_threshold_min, 1e-5), 0.0, 1.0);
            contribution = pow(contribution, falloff_power);
        }
        occlusion += contribution;
        ++valid_samples;
    }
    if (valid_samples == 0)
        return 1.0;
    float factor = 1.0 - (occlusion / float(valid_samples)) * ao_intensity;
    factor = clamp(factor, mix(side_floor, up_floor, up_factor), 1.0);
    return factor * (1.0 + up_factor * up_brightness_boost);
}

void main()
{
    vec3 color = texture(color_texture, tex_coord).rgb;
    float center_depth = texture(depth_texture, tex_coord).r;
    if (center_depth >= 0.99999) {
        frag_color = vec4(color, 1.0);
        return;
    }

    vec3 world_pos = world_from_depth(tex_coord, center_depth);
    if (skip_bed_plane != 0 && abs(world_pos.z) < 0.01) {
        frag_color = vec4(color, 1.0);
        return;
    }
    vec3 normal = depth_normal(tex_coord, center_depth, world_pos);

    color *= ambient_occlusion(tex_coord, center_depth, normal);
    frag_color = vec4(color, 1.0);
}
