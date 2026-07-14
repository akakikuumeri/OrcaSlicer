#version 140

// First stage of toolpath AO. It writes an occlusion factor, not colour: the
// second stage can therefore filter only the noisy panel-scale AO and leave
// the coloured extrusion raster perfectly sharp.

uniform sampler2D depth_texture;
uniform vec2 inv_tex_size;
uniform float z_near;
uniform float z_far;
uniform float ao_intensity;
uniform float ao_radius_mm;
uniform float ao_bias_mm;
uniform float ao_max_depth_mm;
uniform float groove_strength;
uniform float panel_radius_mm;
uniform float panel_max_depth_mm;
uniform float panel_strength;
uniform float bed_contact_strength;
uniform int is_ortho;
uniform float px_per_mm;
uniform mat4 inverse_view_projection_matrix;

in vec2 tex_coord;
out vec4 frag_color;

float linearize_depth(float depth)
{
    if (depth >= 0.9999) return z_far;
    if (is_ortho != 0) return mix(z_near, z_far, depth);
    float z = depth * 2.0 - 1.0;
    return (2.0 * z_near * z_far) / (z_far + z_near - z * (z_far - z_near));
}

float sample_depth(vec2 uv) { return linearize_depth(texture(depth_texture, uv).r); }
bool is_background(float d) { return d >= z_far * 0.995; }

void main()
{
    float depth_c = sample_depth(tex_coord);
    if (is_background(depth_c)) {
        frag_color = vec4(1.0);
        return;
    }

    vec4 world_h = inverse_view_projection_matrix * vec4(tex_coord * 2.0 - 1.0, texture(depth_texture, tex_coord).r * 2.0 - 1.0, 1.0);
    float world_z = world_h.z / max(world_h.w, 1e-6);

    float local_px_per_mm = max(px_per_mm, 1e-4);
    if (is_ortho == 0) local_px_per_mm *= z_near / max(depth_c, z_near);
    float mm_per_px = 1.0 / local_px_per_mm;
    float radius_mm = max(ao_radius_mm, 0.05);
    float bias_mm = max(ao_bias_mm, 0.0);
    float max_depth_mm = max(ao_max_depth_mm, bias_mm + 1e-4);

    // A view-facing normal reconstructed from linear depth. The hemisphere
    // term below rejects samples that lie on the open side of a bead, which is
    // what causes the familiar floating SSAO outline at a silhouette.
    float dzdx = dFdx(depth_c) / mm_per_px;
    float dzdy = dFdy(depth_c) / mm_per_px;
    vec3 normal = normalize(vec3(-dzdx, -dzdy, -1.0));

    const vec2 directions[8] = vec2[](
        vec2(1.0, 0.0), vec2(0.707, 0.707), vec2(0.0, 1.0), vec2(-0.707, 0.707),
        vec2(-1.0, 0.0), vec2(-0.707, -0.707), vec2(0.0, -1.0), vec2(0.707, -0.707)
    );

    // The plate gets a separate contact-shadow channel. It is only composed
    // through the plate stencil, so generic AO can never turn the entire bed
    // grey. A nearby, closer toolpath sample is the occluder for this pixel.
    if (abs(world_z) < 0.08) {
        float contact = 0.0;
        float contact_radius = min(max(0.7, radius_mm * 1.25), 2.5);
        for (int i = 0; i < 8; ++i) {
            for (int step = 1; step <= 2; ++step) {
                float distance_mm = contact_radius * float(step) * 0.5;
                float sd = sample_depth(tex_coord + directions[i] * distance_mm * local_px_per_mm * inv_tex_size);
                if (is_background(sd)) continue;
                float height = depth_c - sd;
                contact += smoothstep(0.03, 0.22, height) * (1.0 - smoothstep(0.9, 1.8, height));
            }
        }
        float bed_ao = max(0.55, 1.0 - contact * clamp(ao_intensity, 0.0, 1.0) * clamp(bed_contact_strength, 0.0, 3.0) * 0.09);
        frag_color = vec4(1.0, bed_ao, 1.0, 1.0);
        return;
    }

    // Micro pass: short samples concentrate on the valleys between deposited
    // beads. It deliberately keeps close occluders; these are useful grooves,
    // not the broad discontinuities the old shader mistook for all AO.
    float groove = 0.0;
    float groove_radius = min(max(0.28, radius_mm * 0.38), 0.85);
    for (int i = 0; i < 8; ++i) {
        vec2 offset_mm = directions[i] * groove_radius;
        vec2 uv = tex_coord + offset_mm * local_px_per_mm * inv_tex_size;
        float sd = sample_depth(uv);
        if (is_background(sd)) continue;
        vec3 to_sample = vec3(offset_mm, sd - depth_c);
        float hemisphere = max(dot(normal, normalize(to_sample)), 0.0);
        float height = depth_c - sd;
        groove += hemisphere * smoothstep(bias_mm, bias_mm + 0.18, height) *
                  (1.0 - smoothstep(0.75 * max_depth_mm, max_depth_mm, height));
    }
    groove /= 8.0;

    // Panel pass: horizon samples at three radii find larger recessed regions
    // without turning every closer neighbour into a solid dark outline.
    float panel = 0.0;
    for (int i = 0; i < 8; ++i) {
        float horizon = 0.0;
        for (int step = 1; step <= 3; ++step) {
            float distance_mm = max(panel_radius_mm, 1.0) * float(step) / 3.0;
            vec2 offset_mm = directions[i] * distance_mm;
            vec2 uv = tex_coord + offset_mm * local_px_per_mm * inv_tex_size;
            float sd = sample_depth(uv);
            if (is_background(sd)) continue;
            vec3 to_sample = vec3(offset_mm, sd - depth_c);
            float hemisphere = max(dot(normal, normalize(to_sample)), 0.0);
            float height = depth_c - sd - bias_mm;
            float depth_fade = 1.0 - smoothstep(0.75 * panel_max_depth_mm, panel_max_depth_mm, max(height, 0.0));
            float slope = clamp(height / max(distance_mm, 1e-4), 0.0, 1.0) * depth_fade;
            horizon = max(horizon, slope * hemisphere);
        }
        panel += horizon;
    }
    panel /= 8.0;

    // Horizon sampling is intentionally averaged over all directions; without
    // this compensation it yields only a few percent darkening at the normal
    // Preview intensity and looks as if SSAO is disabled.
    float occlusion = clamp(groove * 2.35 * clamp(groove_strength, 0.0, 3.0) +
                            panel * 1.55 * clamp(panel_strength, 0.0, 3.0), 0.0, 1.0);
    float ao = max(0.42, 1.0 - occlusion * clamp(ao_intensity, 0.0, 1.0));
    frag_color = vec4(ao, 1.0, 1.0, 1.0);
}
