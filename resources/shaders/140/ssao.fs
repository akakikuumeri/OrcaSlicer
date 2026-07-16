#version 140

/**
 * SSAO Shader - GLSL 140 version with sharp depth threshold
 * Only darkens valleys/concave areas, ignores smooth variations
 */

uniform sampler2D color_texture;
uniform sampler2D depth_texture;
uniform sampler2D normal_texture;   
uniform float z_near;
uniform float z_far;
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

in vec2 tex_coord;
out vec4 frag_color;

float linearize_depth(float depth)
{
    float z = depth * 2.0 - 1.0;
    return (2.0 * z_near * z_far) / (z_far + z_near - z * (z_far - z_near));
}

void main()
{
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    vec3 color = texture(color_texture, tex_coord).rgb;
    float center_depth = linearize_depth(texelFetch(depth_texture, pixel, 0).r);

    // Raytraced Preview supplies a private depth texture. Its window depth
    // attachment can be from an earlier fast frame, so do not rely on the
    // window stencil to identify the bed. Reconstructing from the sampled
    // depth keeps the plate exclusion in the same image as the AO samples.
    if (skip_bed_plane != 0) {
        vec4 h = inverse_view_projection_matrix * vec4(tex_coord * 2.0 - 1.0,
                                                        texelFetch(depth_texture, pixel, 0).r * 2.0 - 1.0, 1.0);
        if (abs(h.z / max(h.w, 1e-6)) < 0.01) {
            frag_color = vec4(color, 1.0);
            return;
        }
    }
    
    // Sample normal buffer (stored as RGB in 0-1 range, convert to -1 to 1)
    vec3 normal_center = texelFetch(normal_texture, pixel, 0).rgb * 2.0 - 1.0;
    normal_center = normalize(normal_center);
    
    // Calculate upward-facing factor (Z-up coordinate system)
    float up_factor = clamp(normal_center.z * 1.5, 0.0, 1.0);
    
    // Adaptive radius in pixel space
    int radius = max(1, int(round(mix(radius_min_px, radius_max_px,
                                      clamp(center_depth / z_far, 0.0, 1.0)))));

    // Optimized sampling pattern
    const ivec2 offsets[12] = ivec2[](
        ivec2(1, 0),  ivec2(-1, 0),  ivec2(0, 1),  ivec2(0, -1),
        ivec2(1, 1),  ivec2(-1, 1),  ivec2(1, -1), ivec2(-1, -1),
        ivec2(2, 0),  ivec2(-2, 0),  ivec2(0, 2),  ivec2(0, -2)
    );

    float occlusion = 0.0;
    int valid_samples = 0;

    for (int i = 0; i < 12; i++) {
        ivec2 sample_pixel = pixel + offsets[i] * radius;
        
        if (sample_pixel.x < 0 || sample_pixel.y < 0) 
            continue;
        
        float sample_depth = linearize_depth(texelFetch(depth_texture, sample_pixel, 0).r);
        
        // Sample normal at neighbor
        vec3 normal_sample = texelFetch(normal_texture, sample_pixel, 0).rgb * 2.0 - 1.0;
        
        // Depth difference (positive if neighbor is closer to camera)
        float depth_diff = center_depth - sample_depth;
        
        // Sharp depth threshold ===
        // Minimum depth difference to consider occlusion (ignores small variations)
        float contribution = 0.0;
        if (depth_diff > depth_threshold_min) {
            // Abrupt mapping with power curve
            contribution = (depth_diff - depth_threshold_min) /
                           max(depth_threshold_max - depth_threshold_min, 1e-5);
            contribution = clamp(contribution, 0.0, 1.0);
            contribution = pow(contribution, falloff_power);
        }
        
        // Reduce occlusion on planar surfaces (similar normals)
        float normal_similarity = dot(normal_center, normal_sample);
        float planar_factor = smoothstep(normal_min, max(normal_max, normal_min + 1e-4), normal_similarity);
        contribution *= (1.0 - planar_factor * normal_rejection);
        
        occlusion += contribution;
        valid_samples++;
    }

    if (valid_samples > 0) {
        // Calculate ambient occlusion factor with higher base intensity
        float ao_factor = 1.0 - (occlusion / float(valid_samples)) * ao_intensity;
        
        // Keep bright areas clean (higher minimum for upward-facing surfaces)
        float ao_min = mix(side_floor, up_floor, up_factor);
        ao_factor = clamp(ao_factor, ao_min, 1.0);
        
        // Slight brightness boost for upward-facing surfaces
        float brightness_boost = 1.0 + up_factor * up_brightness_boost;
        ao_factor = ao_factor * brightness_boost;
        
        occlusion = ao_factor;
    } else {
        occlusion = 1.0;
    }

    frag_color = vec4(color * occlusion, 1.0);
}
