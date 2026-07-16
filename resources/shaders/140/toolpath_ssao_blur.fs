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
uniform float reflection_strength;
uniform mat4 inverse_view_projection_matrix;
uniform mat4 view_projection_matrix;
uniform vec3 camera_position;

in vec2 tex_coord;
out vec4 frag_color;

float linearize_depth(float depth)
{
    if (depth >= 0.9999) return z_far;
    if (is_ortho != 0) return mix(z_near, z_far, depth);
    float z = depth * 2.0 - 1.0;
    return (2.0 * z_near * z_far) / (z_near + z_far - z * (z_far - z_near));
}

vec3 world_position(vec2 uv, float depth)
{
    vec4 h = inverse_view_projection_matrix * vec4(uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
    return h.xyz / max(h.w, 1e-6);
}

// Short, deliberately dark SSR ray. It is a visual cue for nearby upright
// walls reflected in broad top faces, not a physical mirror.
float top_face_reflection(vec2 uv, float depth)
{
    if (reflection_strength <= 0.0 || depth >= 0.9999) return 0.0;
    vec3 p = world_position(uv, depth);
    vec3 dx = dFdx(p), dy = dFdy(p);
    vec3 n = normalize(cross(dx, dy));
    if (n.z < 0.0) n = -n;
    float top = smoothstep(0.55, 0.92, n.z);
    if (top <= 0.0) return 0.0;
    // Continue the camera ray after its mirror bounce. On a horizontal top
    // face this points back/up toward the upright wall seen in reflection.
    vec3 reflected_ray = reflect(normalize(p - camera_position), n);
    for (int i = 1; i <= 6; ++i) {
        vec3 q = p + reflected_ray * (float(i) * 0.75);
        vec4 clip = view_projection_matrix * vec4(q, 1.0);
        if (clip.w <= 1e-5) continue;
        vec3 ndc = clip.xyz / clip.w;
        vec2 hit_uv = ndc.xy * 0.5 + 0.5;
        if (any(lessThan(hit_uv, vec2(0.01))) || any(greaterThan(hit_uv, vec2(0.99)))) continue;
        float scene_depth = texture(depth_texture, hit_uv).r;
        if (scene_depth < ndc.z * 0.5 + 0.5 - 0.001) {
            float dark = 1.0 - dot(texture(color_texture, hit_uv).rgb, vec3(0.2126, 0.7152, 0.0722));
            return top * clamp(dark * reflection_strength, 0.0, 0.35) * (1.0 - float(i - 1) / 6.0);
        }
    }
    return 0.0;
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
    // Composite both factors at once. A second opaque fullscreen draw for the
    // green bed channel would otherwise replace the red filament AO with 1.0
    // everywhere outside the plate.
    float factor = clamp(ao.r, 0.42, 1.0) * clamp(ao.g, 0.55, 1.0);
    factor *= 1.0 - top_face_reflection(tex_coord, texture(depth_texture, tex_coord).r);
    frag_color = vec4(base * factor, 1.0);
}
