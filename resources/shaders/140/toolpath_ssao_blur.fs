#version 140

// Second stage: a compact bilateral filter applied to AO alone. Depth weights
// keep groove shading inside a bead/panel instead of bleeding across its edge.
uniform sampler2D color_texture;
uniform sampler2D depth_texture;
uniform sampler2D ao_texture;
uniform vec2 inv_tex_size;
uniform float z_near;
uniform float z_far;
uniform int is_ortho;
uniform int composite_bed_contact;
uniform float blur_sharpness;

in vec2 tex_coord;
out vec4 frag_color;

float linearize_depth(float depth)
{
    if (depth >= 0.9999) return z_far;
    if (is_ortho != 0) return mix(z_near, z_far, depth);
    float z = depth * 2.0 - 1.0;
    return (2.0 * z_near * z_far) / (z_near + z_far - z * (z_far - z_near));
}

void main()
{
    vec3 base = texture(color_texture, tex_coord).rgb;
    float center_depth = linearize_depth(texture(depth_texture, tex_coord).r);
    vec2 sum = texture(ao_texture, tex_coord).rg * 4.0;
    float weight_sum = 4.0;
    const vec2 taps[8] = vec2[](vec2(-1.0,-1.0), vec2(0.0,-1.0), vec2(1.0,-1.0), vec2(-1.0,0.0),
                                vec2(1.0,0.0), vec2(-1.0,1.0), vec2(0.0,1.0), vec2(1.0,1.0));
    for (int i = 0; i < 8; ++i) {
        vec2 uv = tex_coord + taps[i] * inv_tex_size;
        float sample_depth = linearize_depth(texture(depth_texture, uv).r);
        float depth_weight = exp(-abs(sample_depth - center_depth) * blur_sharpness);
        float spatial_weight = (abs(taps[i].x) + abs(taps[i].y) > 1.5) ? 0.5 : 1.0;
        float weight = depth_weight * spatial_weight;
        sum += texture(ao_texture, uv).rg * weight;
        weight_sum += weight;
    }
    vec2 ao = sum / weight_sum;
    float factor = composite_bed_contact != 0 ? clamp(ao.g, 0.55, 1.0) : clamp(ao.r, 0.42, 1.0);
    frag_color = vec4(base * factor, 1.0);
}
