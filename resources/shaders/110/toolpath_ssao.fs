#version 110

// Contact SSAO for thin toolpath geometry.
// Supports orthographic (default preview) and perspective cameras.

uniform sampler2D depth_texture;
uniform vec2 inv_tex_size;
uniform float z_near;
uniform float z_far;
uniform float ao_intensity;
uniform float ao_radius_mm;
uniform float bed_contact_strength;
uniform int is_ortho;
// Pixels per world mm at the target plane — keeps the AO kernel a fixed
// world size so the effect is stable across zoom levels.
uniform float px_per_mm;
uniform mat4 inverse_view_projection_matrix;

varying vec2 tex_coord;

float linearize_depth(float depth)
{
    if (depth >= 0.9999)
        return z_far;
    if (is_ortho != 0)
        return mix(z_near, z_far, depth);
    float z = depth * 2.0 - 1.0;
    return (2.0 * z_near * z_far) / (z_far + z_near - z * (z_far - z_near));
}
float sample_depth(vec2 uv)
{
    return linearize_depth(texture2D(depth_texture, uv).r);
}

void main()
{
    float depth_c = sample_depth(tex_coord);

    if (depth_c >= z_far * 0.998) {
        gl_FragColor = vec4(1.0);
        return;
    }

    vec4 world_h = inverse_view_projection_matrix * vec4(tex_coord * 2.0 - 1.0,
                                                          texture2D(depth_texture, tex_coord).r * 2.0 - 1.0, 1.0);
    float world_z = world_h.z / max(world_h.w, 0.000001);
    float local_px_per_mm = max(px_per_mm, 0.0001);
    if (is_ortho == 0)
        local_px_per_mm *= z_near / max(depth_c, z_near);

    // Keep the plate-contact channel tied to the actual Z=0 plate plane. A
    // wider band makes a thin first layer masquerade as the bed.
    if (abs(world_z) < 0.01) {
        vec2 directions[8];
        directions[0]=vec2(1.,0.); directions[1]=vec2(.707,.707); directions[2]=vec2(0.,1.); directions[3]=vec2(-.707,.707);
        directions[4]=vec2(-1.,0.); directions[5]=vec2(-.707,-.707); directions[6]=vec2(0.,-1.); directions[7]=vec2(.707,-.707);
        float contact = 0.0;
        float contact_radius = min(max(.7, max(ao_radius_mm, .05) * 1.25), 2.5);
        for (int i=0; i<8; ++i) for (int step=1; step<=2; ++step) {
            float distance_mm = contact_radius * float(step) * .5;
            float sd = sample_depth(tex_coord + directions[i] * distance_mm * local_px_per_mm * inv_tex_size);
            if (sd >= z_far * .995) continue;
            float height = depth_c - sd;
            contact += smoothstep(.03, .22, height) * (1.0 - smoothstep(.9, 1.8, height));
        }
        float bed_ao = max(.55, 1.0 - contact * clamp(ao_intensity, 0.0, 1.0) *
                                        clamp(bed_contact_strength, 0.0, 3.0) * .09);
        gl_FragColor = vec4(1.0, bed_ao, 1.0, 1.0);
        return;
    }

    // Kernel radius fixed in world units (~1 bead), clamped to a sane pixel
    // range — a fixed pixel radius spans many mm when zoomed out and blankets
    // everything in occlusion.
    float radius = (local_px_per_mm > 0.0) ? clamp(0.55 * local_px_per_mm, 2.0, 20.0) : 4.0;

    float bead_eps = 0.08;
    float dx = abs(depth_c - sample_depth(tex_coord + vec2(inv_tex_size.x * 2.0, 0.0)));
    float dy = abs(depth_c - sample_depth(tex_coord + vec2(0.0, inv_tex_size.y * 2.0)));
    float local_range = max(dx, dy);
    if (local_range < bead_eps * 0.15) {
        gl_FragColor = vec4(1.0);
        return;
    }
    vec2 offsets[12];
    offsets[0] = vec2( 1.0,  0.0);
    offsets[1] = vec2(-1.0,  0.0);
    offsets[2] = vec2( 0.0,  1.0);
    offsets[3] = vec2( 0.0, -1.0);
    offsets[4] = vec2( 2.0,  0.0);
    offsets[5] = vec2(-2.0,  0.0);
    offsets[6] = vec2( 0.0,  2.0);
    offsets[7] = vec2( 0.0, -2.0);
    offsets[8] = vec2( 1.0,  1.0);
    offsets[9] = vec2(-1.0,  1.0);
    offsets[10] = vec2( 1.0, -1.0);
    offsets[11] = vec2(-1.0, -1.0);

    float occlusion = 0.0;
    int hits = 0;
    float thresh_min = bead_eps * 0.35;
    float thresh_max = bead_eps * 3.0;

    for (int i = 0; i < 12; ++i) {
        vec2 uv = tex_coord + offsets[i] * inv_tex_size * radius;
        if (uv.x < 0.001 || uv.y < 0.001 || uv.x > 0.999 || uv.y > 0.999)
            continue;

        float diff = depth_c - sample_depth(uv);
        if (diff <= thresh_min)
            continue;
        // Disocclusion: a sample far behind is a different surface, not a
        // nearby occluder — counting it darkens everything when zoomed out.
        if (diff > thresh_max * 2.0)
            continue;

        float w = clamp((diff - thresh_min) / (thresh_max - thresh_min), 0.0, 1.0);
        occlusion += w;
        hits++;
    }

    if (hits == 0) {
        gl_FragColor = vec4(1.0);
        return;
    }

    occlusion /= float(hits);
    float ao = 1.0 - occlusion * clamp(ao_intensity, 0.0, 1.0) * 1.35;
    ao = clamp(ao, 0.45, 1.0);

    // The first pass stores AO factors. The second pass applies them to the
    // captured scene colour, so unit zero remains exclusively depth_texture.
    gl_FragColor = vec4(ao, 1.0, 1.0, 1.0);
}
