#pragma once

#define GLFW_INCLUDE_NONE
#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include "libvgcode/include/Viewer.hpp"
#include "libvgcode/include/GCodeInputData.hpp"
#include "libvgcode/src/Shaders.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "slic3r/GUI/LibVGCode/LibVGCodeWrapper.hpp"

#include <png.h>

#include <csetjmp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace extrusion_preview {

struct GlContext
{
    GLFWwindow* window{ nullptr };

    GlContext(int width, int height)
    {
        if (!glfwInit())
            throw std::runtime_error("glfwInit failed");

        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);

        window = glfwCreateWindow(width, height, "extrusion_preview", nullptr, nullptr);
        if (!window) {
            glfwTerminate();
            throw std::runtime_error("glfwCreateWindow failed");
        }

        glfwMakeContextCurrent(window);

        if (!gladLoaderLoadGL())
            throw std::runtime_error("gladLoaderLoadGL failed");
    }

    ~GlContext()
    {
        if (window)
            glfwDestroyWindow(window);
        glfwTerminate();
    }
};

inline libvgcode::Vec3 normalize(libvgcode::Vec3 v)
{
    const float len = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (len < 1e-8f)
        return { 0.f, 0.f, 1.f };
    return { v[0] / len, v[1] / len, v[2] / len };
}

inline float dot(libvgcode::Vec3 a, libvgcode::Vec3 b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline libvgcode::Vec3 cross(libvgcode::Vec3 a, libvgcode::Vec3 b)
{
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    };
}

inline libvgcode::Mat4x4 look_at(libvgcode::Vec3 eye, libvgcode::Vec3 center, libvgcode::Vec3 up)
{
    const libvgcode::Vec3 f  = normalize({ center[0] - eye[0], center[1] - eye[1], center[2] - eye[2] });
    const libvgcode::Vec3 s  = normalize(cross(f, up));
    const libvgcode::Vec3 u  = cross(s, f);

    libvgcode::Mat4x4 m{};
    m[0]  = s[0];
    m[4]  = s[1];
    m[8]  = s[2];
    m[12] = -dot(s, eye);
    m[1]  = u[0];
    m[5]  = u[1];
    m[9]  = u[2];
    m[13] = -dot(u, eye);
    m[2]  = -f[0];
    m[6]  = -f[1];
    m[10] = -f[2];
    m[14] = dot(f, eye);
    m[15] = 1.f;
    return m;
}

inline libvgcode::Mat4x4 perspective(float fovy_rad, float aspect, float z_near, float z_far)
{
    const float f = 1.f / std::tan(fovy_rad * 0.5f);
    libvgcode::Mat4x4 m{};
    m[0]  = f / aspect;
    m[5]  = f;
    m[10] = (z_far + z_near) / (z_near - z_far);
    m[11] = -1.f;
    m[14] = (2.f * z_far * z_near) / (z_near - z_far);
    return m;
}

inline float perspective_near_px_per_mm(float fovy_rad, float aspect, float z_near, int width)
{
    const float near_width = 2.f * z_near * std::tan(0.5f * fovy_rad) * aspect;
    return near_width > 1e-6f ? static_cast<float>(width) / near_width : 0.f;
}

inline libvgcode::Mat4x4 orthographic(float half_w, float half_h, float z_near, float z_far)
{
    libvgcode::Mat4x4 m{};
    m[0]  = 1.f / half_w;
    m[5]  = 1.f / half_h;
    m[10] = -2.f / (z_far - z_near);
    m[14] = -(z_far + z_near) / (z_far - z_near);
    m[15] = 1.f;
    return m;
}

inline libvgcode::Vec3 bbox_extent(const libvgcode::AABox& box)
{
    return {
        box[1][0] - box[0][0],
        box[1][1] - box[0][1],
        box[1][2] - box[0][2],
    };
}

inline libvgcode::PathVertex extrude_vertex(libvgcode::Vec3 pos, float height = 0.2f, float width = 0.45f)
{
    libvgcode::PathVertex v;
    v.position = pos;
    v.height   = height;
    v.width    = width;
    v.type     = libvgcode::EMoveType::Extrude;
    v.role     = libvgcode::EGCodeExtrusionRole::ExternalPerimeter;
    return v;
}

inline libvgcode::GCodeInputData make_l_corner_path()
{
    // Short arms so the corner dominates the frame (corner at the middle vertex).
    libvgcode::GCodeInputData data;
    data.vertices = {
        extrude_vertex({ -18.f, 0.f, 0.f }),
        extrude_vertex({ 0.f, 0.f, 0.f }),
        extrude_vertex({ 0.f, 18.f, 0.f }),
    };
    return data;
}

// Render-space Z for an extrusion vertex (Viewer shifts down by half height).
inline float extrusion_render_z(const libvgcode::PathVertex& v)
{
    return v.position[2] - 0.5f * v.height;
}

// Camera on the exterior (convex) side of a 90-degree XY corner.
inline void frame_xy_corner(const libvgcode::PathVertex& corner_vertex,
                            float width_scale,
                            float height_scale,
                            libvgcode::Vec3& eye,
                            libvgcode::Vec3& center)
{
    const float half_w = 0.5f * corner_vertex.width * width_scale;
    const float half_h = 0.5f * corner_vertex.height * height_scale;
    const float bead   = std::max(half_w, half_h);
    const float dist   = bead * 28.f;

    center = {
        corner_vertex.position[0],
        corner_vertex.position[1],
        extrusion_render_z(corner_vertex),
    };
    // Exterior of +X then +Y turn sits in the +X,-Y quadrant from the corner.
    eye = {
        center[0] + dist * 0.75f,
        center[1] - dist * 0.75f,
        center[2] + dist * 0.55f,
    };
}

// Long straight run: merges into a single polyline chunk with a long AABB —
// the worst case for grazing-angle raymarch stalls. Emits g-code style
// boundary duplicates so chunk splits land on zero-length edges as in the app.
inline libvgcode::GCodeInputData make_long_straight_path(int segments = 20, float length = 40.f)
{
    libvgcode::GCodeInputData data;
    data.vertices.reserve(2 * static_cast<size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
        data.vertices.push_back(extrude_vertex({ -0.5f * length + length * t, 0.f, 0.f }));
        if (i > 0 && i < segments)
            data.vertices.push_back(extrude_vertex({ -0.5f * length + length * t, 0.f, 0.f }));
    }
    return data;
}

inline libvgcode::GCodeInputData make_gentle_arc_path(int segments = 24)
{
    libvgcode::GCodeInputData data;
    const float radius = 40.f;
    const float arc_span = libvgcode::PI * 0.5f;
    data.vertices.reserve(static_cast<size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
        const float a = -arc_span * 0.5f + arc_span * t;
        data.vertices.push_back(extrude_vertex({
            radius * std::cos(a),
            radius * std::sin(a),
            0.f,
        }));
    }
    return data;
}

inline void compile_libvgcode_shaders()
{
    auto compile = [](const char* name, const char* vs, const char* fs) {
        const GLuint vs_id = glCreateShader(GL_VERTEX_SHADER);
        glShaderSource(vs_id, 1, &vs, nullptr);
        glCompileShader(vs_id);
        GLint ok = GL_FALSE;
        glGetShaderiv(vs_id, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[4096];
            GLsizei len = 0;
            glGetShaderInfoLog(vs_id, sizeof(log), &len, log);
            glDeleteShader(vs_id);
            throw std::runtime_error(std::string("vertex shader ") + name + ": " + log);
        }

        const GLuint fs_id = glCreateShader(GL_FRAGMENT_SHADER);
        glShaderSource(fs_id, 1, &fs, nullptr);
        glCompileShader(fs_id);
        glGetShaderiv(fs_id, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[4096];
            GLsizei len = 0;
            glGetShaderInfoLog(fs_id, sizeof(log), &len, log);
            glDeleteShader(vs_id);
            glDeleteShader(fs_id);
            throw std::runtime_error(std::string("fragment shader ") + name + ": " + log);
        }

        const GLuint prog = glCreateProgram();
        glAttachShader(prog, vs_id);
        glAttachShader(prog, fs_id);
        glLinkProgram(prog);
        glGetProgramiv(prog, GL_LINK_STATUS, &ok);
        glDeleteShader(vs_id);
        glDeleteShader(fs_id);
        if (!ok) {
            char log[4096];
            GLsizei len = 0;
            glGetProgramInfoLog(prog, sizeof(log), &len, log);
            glDeleteProgram(prog);
            throw std::runtime_error(std::string("link ") + name + ": " + log);
        }
        glDeleteProgram(prog);
    };

    compile("segments", libvgcode::Segments_Vertex_Shader, libvgcode::Segments_Fragment_Shader);
}

// Fullscreen toolpath SSAO — keeps parity with resources/shaders/140/toolpath_ssao.fs.
inline const char* Toolpath_SSAO_Vertex_Shader = R"(#version 150
in vec2 v_position;
out vec2 tex_coord;
void main()
{
    tex_coord = v_position * 0.5 + 0.5;
    gl_Position = vec4(v_position, 0.0, 1.0);
}
)";

inline const char* Toolpath_SSAO_Fragment_Shader = R"(#version 150
// Keep this source in lockstep with resources/shaders/140/toolpath_ssao.fs.
uniform sampler2D color_texture;
uniform sampler2D depth_texture;
uniform vec2 inv_tex_size;
uniform float z_near;
uniform float z_far;
uniform float ao_intensity;
uniform float ao_radius_mm;
uniform float ao_bias_mm;
uniform float ao_max_depth_mm;
uniform int is_ortho;
uniform float px_per_mm;
in vec2 tex_coord;
out vec4 frag_color;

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
    return linearize_depth(texture(depth_texture, uv).r);
}

bool is_background(float d)
{
    return d >= z_far * 0.995;
}

void main()
{
    vec3 base = texture(color_texture, tex_coord).rgb;
    float depth_c = sample_depth(tex_coord);
    if (is_background(depth_c)) {
        frag_color = vec4(base, 1.0);
        return;
    }

    float local_px_per_mm = max(px_per_mm, 1e-4);
    if (is_ortho == 0)
        local_px_per_mm *= z_near / max(depth_c, z_near);
    float mm_per_px = 1.0 / local_px_per_mm;
    float radius_mm = max(ao_radius_mm, 0.05);
    float bias_mm = max(ao_bias_mm, 0.0);
    float max_depth_mm = max(ao_max_depth_mm, bias_mm + 1e-4);
    float radius_px = clamp(radius_mm / mm_per_px, 1.0, 24.0);

    const vec2 offsets[8] = vec2[](
        vec2( 1.0,  0.0), vec2(-1.0,  0.0),
        vec2( 0.0,  1.0), vec2( 0.0, -1.0),
        vec2( 0.71, 0.71), vec2(-0.71, 0.71),
        vec2( 0.71,-0.71), vec2(-0.71,-0.71)
    );

    float occlusion = 0.0;
    const float inner_scale = 0.48;
    const float outer_weight = 0.55;
    const float normalizer = 8.0 * (1.0 + outer_weight);
    float depth_band_mm = max(max_depth_mm - bias_mm, 1e-4);
    float onset_mm = min(max(0.015, min(0.25 * radius_mm, 0.35 * max_depth_mm)), 0.45 * depth_band_mm);
    float cutoff_mm = min(max(0.04, min(0.35 * radius_mm, 0.30 * max_depth_mm)), 0.45 * depth_band_mm);
    float cutoff_start = max(bias_mm + onset_mm, max_depth_mm - cutoff_mm);

    for (int i = 0; i < 8; ++i) {
        for (int ring = 0; ring < 2; ++ring) {
            float scale = ring == 0 ? inner_scale : 1.0;
            float weight = ring == 0 ? 1.0 : outer_weight;
            vec2 uv = tex_coord + offsets[i] * inv_tex_size * radius_px * scale;
            if (uv.x < 0.001 || uv.y < 0.001 || uv.x > 0.999 || uv.y > 0.999)
                continue;

            float sd = sample_depth(uv);
            if (is_background(sd))
                continue;

            float diff = depth_c - sd;
            float near_fade = smoothstep(bias_mm, bias_mm + onset_mm, diff);
            float far_fade = 1.0 - smoothstep(cutoff_start, max_depth_mm, diff);
            occlusion += weight * near_fade * far_fade;
        }
    }

    occlusion = clamp(occlusion / normalizer, 0.0, 1.0);
    float ao = 1.0 - occlusion * clamp(ao_intensity, 0.0, 1.0);
    ao = clamp(ao, 0.42, 1.0);
    frag_color = vec4(base * ao, 1.0);
}
)";

inline GLuint compile_shader_program(const char* name, const char* vs, const char* fs)
{
    auto compile_stage = [&](GLenum type, const char* src) {
        const GLuint id = glCreateShader(type);
        glShaderSource(id, 1, &src, nullptr);
        glCompileShader(id);
        GLint ok = GL_FALSE;
        glGetShaderiv(id, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[4096];
            GLsizei len = 0;
            glGetShaderInfoLog(id, sizeof(log), &len, log);
            glDeleteShader(id);
            throw std::runtime_error(std::string(type == GL_VERTEX_SHADER ? "vertex " : "fragment ") +
                                     name + ": " + log);
        }
        return id;
    };

    const GLuint vs_id = compile_stage(GL_VERTEX_SHADER, vs);
    const GLuint fs_id = compile_stage(GL_FRAGMENT_SHADER, fs);
    const GLuint prog = glCreateProgram();
    glAttachShader(prog, vs_id);
    glAttachShader(prog, fs_id);
    glBindAttribLocation(prog, 0, "v_position");
    glLinkProgram(prog);
    GLint ok = GL_FALSE;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    glDeleteShader(vs_id);
    glDeleteShader(fs_id);
    if (!ok) {
        char log[4096];
        GLsizei len = 0;
        glGetProgramInfoLog(prog, sizeof(log), &len, log);
        glDeleteProgram(prog);
        throw std::runtime_error(std::string("link ") + name + ": " + log);
    }
    return prog;
}

inline void apply_toolpath_ssao(GLuint color_tex, GLuint depth_tex, GLuint out_tex,
                                int width, int height, float z_near, float z_far,
                                bool ortho, float px_per_mm, float ao_intensity,
                                float ao_radius_mm = 1.5f, float ao_bias_mm = 0.05f,
                                float ao_max_depth_mm = 2.0f)
{
    const GLuint prog = compile_shader_program("toolpath_ssao", Toolpath_SSAO_Vertex_Shader,
                                               Toolpath_SSAO_Fragment_Shader);

    GLuint fbo = 0;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, out_tex, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        glDeleteProgram(prog);
        glDeleteFramebuffers(1, &fbo);
        throw std::runtime_error("SSAO FBO incomplete");
    }

    const float quad[] = { -1.f, -1.f, 1.f, -1.f, -1.f, 1.f, 1.f, 1.f };
    GLuint vao = 0;
    GLuint vbo = 0;
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr);

    glDisable(GL_DEPTH_TEST);
    glUseProgram(prog);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, color_tex);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, depth_tex);
    glUniform1i(glGetUniformLocation(prog, "color_texture"), 0);
    glUniform1i(glGetUniformLocation(prog, "depth_texture"), 1);
    glUniform2f(glGetUniformLocation(prog, "inv_tex_size"), 1.f / float(width), 1.f / float(height));
    glUniform1f(glGetUniformLocation(prog, "z_near"), z_near);
    glUniform1f(glGetUniformLocation(prog, "z_far"), z_far);
    glUniform1f(glGetUniformLocation(prog, "ao_intensity"), ao_intensity);
    glUniform1f(glGetUniformLocation(prog, "ao_radius_mm"), ao_radius_mm);
    glUniform1f(glGetUniformLocation(prog, "ao_bias_mm"), ao_bias_mm);
    glUniform1f(glGetUniformLocation(prog, "ao_max_depth_mm"), ao_max_depth_mm);
    glUniform1i(glGetUniformLocation(prog, "is_ortho"), ortho ? 1 : 0);
    glUniform1f(glGetUniformLocation(prog, "px_per_mm"), px_per_mm);

    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);

    glDeleteBuffers(1, &vbo);
    glDeleteVertexArrays(1, &vao);
    glDeleteFramebuffers(1, &fbo);
    glDeleteProgram(prog);
}

inline bool write_png_rgba(const std::filesystem::path& path, int width, int height, const std::vector<uint8_t>& rgba)
{
    FILE* fp = nullptr;
#if defined(_WIN32)
    if (fopen_s(&fp, path.string().c_str(), "wb") != 0 || fp == nullptr)
        return false;
#else
    fp = std::fopen(path.string().c_str(), "wb");
    if (!fp)
        return false;
#endif

    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (!png) {
        std::fclose(fp);
        return false;
    }

    png_infop info = png_create_info_struct(png);
    if (!info) {
        png_destroy_write_struct(&png, nullptr);
        std::fclose(fp);
        return false;
    }

    if (setjmp(png_jmpbuf(png))) {
        png_destroy_write_struct(&png, &info);
        std::fclose(fp);
        return false;
    }

    png_init_io(png, fp);
    png_set_IHDR(png, info, width, height, 8, PNG_COLOR_TYPE_RGBA, PNG_INTERLACE_NONE,
                 PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);

    std::vector<uint8_t> row(static_cast<size_t>(width) * 4);
    for (int y = 0; y < height; ++y) {
        const int src_y = height - 1 - y;
        std::memcpy(row.data(), rgba.data() + static_cast<size_t>(src_y) * width * 4, row.size());
        png_bytep row_ptr = row.data();
        png_write_row(png, row_ptr);
    }

    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    std::fclose(fp);
    return true;
}

struct RenderOptions
{
    int   width              = 1280;
    int   height             = 960;
    int   raymarch_steps     = 16;   // libvgcode / app default
    int   max_chunk_vertices = 8;    // libvgcode / app default
    bool  tight_proxy        = true;
    bool  individual_edge_sdf = false;
    bool  skinny_chunk_sdf  = false;
    bool  inner_core_depth_guard = true;
    float lod_min_bead_px    = 0.f;  // 0 = LOD off
    float px_per_mm          = 0.f;  // 0 = unset (ortho derives it automatically)
    bool  ortho              = false;
    float ortho_half_h       = 10.f; // world mm of half the viewport height (ortho only)
    libvgcode::EExtrusionCrossSection cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    libvgcode::EExtrusionOverlap overlap = libvgcode::EExtrusionOverlap::LightOnTop;
    bool  debug_chunk_tint   = false;
    bool  show_retractions   = false;
    bool  show_extrusions    = true;
    // Matches GLCanvas3D toolpath SSAO post-process (simple contact AO).
    bool  ssao_enabled       = false;
    float ssao_intensity     = 0.65f;
    float ssao_radius_mm     = 1.50f;
    float ssao_bias_mm       = 0.05f;
    float ssao_max_depth_mm  = 2.00f;
    // Zero means all layers. Otherwise render this contiguous range, as the
    // preview layer slider does. Keeping this in the common render path makes
    // production G-code scenes exercise the same visibility code as the app.
    size_t visible_layer_first = 0;
    size_t visible_layer_count = 0;
    // Renders via Viewer::render_fast_preview (unshaded-mesh interactive
    // stand-in) instead of the normal SDF raymarch. Desktop only.
    bool  fast_preview       = false;
    // Zero renders in one call. A positive value accumulates the same detailed
    // image through Viewer::render_progressive using this instance batch size.
    size_t progressive_batch_size = 0;
    // Raymarch Phong terms (see ExtrusionRenderSettings). Defaults mirror the
    // struct defaults ("current ray settings") so existing scenes are unaffected.
    float ambient            = 0.15f;
    float diffuse            = 0.65f;
    float specular           = 0.3f;
    float shininess          = 110.0f;
    float backlight          = 0.35f;
    float rim                = 0.35f;
    bool  window_reflection  = true;
    bool  screen_space_reflection = false;
    float screen_space_reflection_strength = 0.22f;
    float screen_space_reflection_max_distance_mm = 6.0f;
    float screen_space_reflection_distance_falloff_power = 2.0f;
    float screen_space_reflection_top_normal_min = 0.72f;
    float screen_space_reflection_min_height_mm = 0.12f;
    bool  surface_grain      = true;
    // Fast/vanilla-preview Phong terms, independent of the raymarch ones
    // above. Mirrors the shipped ExtrusionRenderSettings defaults (see Types.hpp).
    float fast_ambient       = 0.45f;
    float fast_diffuse       = 0.6f;
    float fast_specular      = 0.6f;
    float fast_shininess     = 20.0f;
};

inline std::vector<uint8_t> render_preview_rgba(const libvgcode::GCodeInputData& path_data,
                                                libvgcode::Vec3 eye,
                                                libvgcode::Vec3 center,
                                                const RenderOptions& opts = {})
{
    const int width  = opts.width;
    const int height = opts.height;

    GlContext ctx(width, height);
    compile_libvgcode_shaders();

    libvgcode::Viewer viewer;
    const char* version = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    viewer.init(version ? version : "3.2");

    libvgcode::ExtrusionRenderSettings er;
    er.raymarch_steps     = opts.raymarch_steps;
    er.max_chunk_vertices = opts.max_chunk_vertices;
    er.tight_proxy        = opts.tight_proxy;
    er.individual_edge_sdf = opts.individual_edge_sdf;
    er.skinny_chunk_sdf   = opts.skinny_chunk_sdf;
    er.inner_core_depth_guard = opts.inner_core_depth_guard;
    er.cross_section      = opts.cross_section;
    er.overlap            = opts.overlap;
    er.lod_min_bead_px    = opts.lod_min_bead_px;
    er.debug_chunk_tint = opts.debug_chunk_tint;
    er.ambient            = opts.ambient;
    er.diffuse            = opts.diffuse;
    er.specular           = opts.specular;
    er.shininess          = opts.shininess;
    er.backlight          = opts.backlight;
    er.rim                = opts.rim;
    er.window_reflection  = opts.window_reflection;
    er.screen_space_reflection = opts.screen_space_reflection;
    er.screen_space_reflection_strength = opts.screen_space_reflection_strength;
    er.screen_space_reflection_max_distance_mm = opts.screen_space_reflection_max_distance_mm;
    er.screen_space_reflection_distance_falloff_power = opts.screen_space_reflection_distance_falloff_power;
    er.screen_space_reflection_top_normal_min = opts.screen_space_reflection_top_normal_min;
    er.screen_space_reflection_min_height_mm = opts.screen_space_reflection_min_height_mm;
    er.surface_grain      = opts.surface_grain;
    er.fast_ambient       = opts.fast_ambient;
    er.fast_diffuse       = opts.fast_diffuse;
    er.fast_specular      = opts.fast_specular;
    er.fast_shininess     = opts.fast_shininess;
    viewer.set_extrusion_render_settings(er);
    if (viewer.get_extrusion_render_settings().inner_core_depth_guard != opts.inner_core_depth_guard)
        throw std::runtime_error("inner-core depth guard setting was not retained by Viewer");
    if (viewer.get_extrusion_render_settings().overlap != opts.overlap)
        throw std::runtime_error("overlap setting was not retained by Viewer");
    // GCodeViewer currently leaves this optional screen-scale input unset.
    // Keep it opt-in here so the default scenes exercise the same renderer
    // state as the application instead of adding harness-only coverage rules.
    viewer.set_screen_px_per_mm(opts.px_per_mm);

    libvgcode::GCodeInputData data = path_data;
    viewer.load(std::move(data));
    if (opts.show_retractions && !viewer.is_option_visible(libvgcode::EOptionType::Retractions))
        viewer.toggle_option_visibility(libvgcode::EOptionType::Retractions);
    if (!opts.show_extrusions && viewer.is_extrusion_role_visible(libvgcode::EGCodeExtrusionRole::ExternalPerimeter))
        viewer.toggle_extrusion_role_visibility(libvgcode::EGCodeExtrusionRole::ExternalPerimeter);
    if (opts.visible_layer_count != 0) {
        const size_t layers = viewer.get_layers_count();
        if (layers == 0)
            throw std::runtime_error("cannot select layers from an empty G-code scene");
        const size_t first = std::min(opts.visible_layer_first, layers - 1);
        const size_t count = std::min(opts.visible_layer_count, layers - first);
        viewer.set_layers_view_range(static_cast<libvgcode::Interval::value_type>(first),
                                     static_cast<libvgcode::Interval::value_type>(first + count - 1));
    }

    GLuint fbo = 0;
    GLuint color_tex = 0;
    GLuint depth_tex = 0;
    GLuint depth_rb = 0;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);

    glGenTextures(1, &color_tex);
    glBindTexture(GL_TEXTURE_2D, color_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_tex, 0);

    // The GUI post-pass belongs only to the raymarched SDF image. The fast
    // diamond preview has no matching settled depth and must remain untouched.
    const bool use_ssao = opts.ssao_enabled && !opts.fast_preview;
    if (use_ssao) {
        glGenTextures(1, &depth_tex);
        glBindTexture(GL_TEXTURE_2D, depth_tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, width, height, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth_tex, 0);
    } else {
        glGenRenderbuffers(1, &depth_rb);
        glBindRenderbuffer(GL_RENDERBUFFER, depth_rb);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_rb);
    }

    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        throw std::runtime_error("FBO incomplete");

    glViewport(0, 0, width, height);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.18f, 0.18f, 0.20f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const libvgcode::Mat4x4 view = look_at(eye, center, { 0.f, 0.f, 1.f });
    const libvgcode::Vec3 ext = bbox_extent(viewer.get_extrusion_bounding_box());
    const float span = std::max({ ext[0], ext[1], ext[2], 1.f });
    const float aspect = static_cast<float>(width) / height;
    const float z_near = 0.05f;
    const float z_far = span * 20.f;
    const libvgcode::Mat4x4 proj = opts.ortho
        ? orthographic(opts.ortho_half_h * aspect, opts.ortho_half_h, z_near, z_far)
        : perspective(libvgcode::PI * 0.12f, aspect, z_near, z_far);

    if (opts.fast_preview)
        viewer.render_fast_preview(view, proj);
    else if (opts.progressive_batch_size == 0)
        viewer.render(view, proj);
    else {
        size_t offset = 0;
        for (;;) {
            const libvgcode::ProgressiveRenderResult progress =
                viewer.render_progressive(view, proj, offset, opts.progressive_batch_size);
            if (progress.complete)
                break;
            if (progress.next_offset <= offset)
                throw std::runtime_error("progressive renderer did not advance");
            offset = progress.next_offset;
        }
    }
    glFinish();

    GLuint read_tex = color_tex;
    GLuint ssao_tex = 0;
    if (use_ssao) {
        float px_per_mm = opts.px_per_mm;
        if (px_per_mm <= 0.f) {
            if (opts.ortho)
                px_per_mm = static_cast<float>(height) / (2.f * opts.ortho_half_h);
            else
                px_per_mm = perspective_near_px_per_mm(libvgcode::PI * 0.12f, aspect, z_near, width);
        }
        glGenTextures(1, &ssao_tex);
        glBindTexture(GL_TEXTURE_2D, ssao_tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        apply_toolpath_ssao(color_tex, depth_tex, ssao_tex, width, height, z_near, z_far,
                            opts.ortho, px_per_mm, opts.ssao_intensity,
                            opts.ssao_radius_mm, opts.ssao_bias_mm, opts.ssao_max_depth_mm);
        read_tex = ssao_tex;
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, read_tex, 0);
    }

    std::vector<uint8_t> pixels(static_cast<size_t>(width) * height * 4);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (depth_rb != 0)
        glDeleteRenderbuffers(1, &depth_rb);
    if (depth_tex != 0)
        glDeleteTextures(1, &depth_tex);
    if (ssao_tex != 0)
        glDeleteTextures(1, &ssao_tex);
    glDeleteTextures(1, &color_tex);
    glDeleteFramebuffers(1, &fbo);

    viewer.shutdown();

    return pixels;
}

inline void render_preview_png(const std::filesystem::path& output_path,
                               const libvgcode::GCodeInputData& path_data,
                               libvgcode::Vec3 eye,
                               libvgcode::Vec3 center,
                               const RenderOptions& opts = {})
{
    const std::vector<uint8_t> pixels = render_preview_rgba(path_data, eye, center, opts);
    if (!write_png_rgba(output_path, opts.width, opts.height, pixels))
        throw std::runtime_error("failed to write png: " + output_path.string());
}

inline libvgcode::GCodeInputData make_retract_marker_path()
{
    libvgcode::GCodeInputData data;
    // Match the active filament to the adjacent external-perimeter bead. This
    // verifies the default shared-filament colour used by every option marker.
    data.tools_colors = { { 255, 125, 56 } };
    libvgcode::PathVertex retract = extrude_vertex({ 0.f, 0.f, 0.f });
    retract.type = libvgcode::EMoveType::Retract;
    // Two adjacent options keep the first retract inside the renderer's
    // half-open visible range, just as real G-code supplies a following move.
    const libvgcode::PathVertex trailing_retract = retract;
    data.vertices = {
        extrude_vertex({ -3.f, 0.f, 0.f }),
        extrude_vertex({ 0.f, 0.f, 0.f }),
        retract,
        trailing_retract,
    };
    return data;
}

inline void render_retract_marker_preview(const std::filesystem::path& output_path,
                                          int width = 1280, int height = 960)
{
    const libvgcode::GCodeInputData path = make_retract_marker_path();
    // Orthographic side profile looking along +Y: extrusion sausage in XZ
    // next to the extrusion-puck marker, for shape critique.
    const libvgcode::Vec3 center = { -0.55f, 0.f, 0.35f };
    const libvgcode::Vec3 eye = { -0.55f, -4.f, 0.35f };
    RenderOptions opts;
    opts.width = width;
    opts.height = height;
    opts.show_retractions = true;
    opts.ortho = true;
    opts.ortho_half_h = 0.90f;
    opts.ssao_enabled = true;
    render_preview_png(output_path, path, eye, center, opts);
}

// Renders the same gentle-arc scene and camera twice, once through the
// normal SDF raymarch and once through Viewer::render_fast_preview, so the
// two PNGs can be eyeballed side by side. SSAO is applied only to the SDF
// image; the fast preview is deliberately unshaded and has no matching depth.
// There is no pixel-equivalence assertion here -- the fast preview is a deliberately
// cheaper approximation, not expected to match exactly.
inline void render_fast_preview_scene(const std::filesystem::path& full_output_path,
                                      const std::filesystem::path& fast_output_path,
                                      int width = 960, int height = 720)
{
    const libvgcode::GCodeInputData path = make_gentle_arc_path(12);
    const libvgcode::PathVertex& mid_v = path.vertices[path.vertices.size() / 2];
    const libvgcode::Vec3 center = { mid_v.position[0], mid_v.position[1], extrusion_render_z(mid_v) };
    const libvgcode::Vec3 radial = normalize({ mid_v.position[0], mid_v.position[1], 0.f });
    const float bead = std::max(0.5f * mid_v.width, 0.5f * mid_v.height);
    const libvgcode::Vec3 eye = {
        center[0] + radial[0] * bead * 7.f,
        center[1] + radial[1] * bead * 7.f,
        center[2] + bead * 3.f,
    };

    RenderOptions opts;
    opts.width = width;
    opts.height = height;
    opts.ssao_enabled = true;
    render_preview_png(full_output_path, path, eye, center, opts);
    opts.fast_preview = true;
    render_preview_png(fast_output_path, path, eye, center, opts);
}

// A broad top-surface patch in front of a wall built from stacked extrusion
// lines. From this camera, reflected view rays from the horizontal receiver
// travel toward the wall, while the wall's own vertical faces must never
// receive the effect.
inline libvgcode::GCodeInputData make_top_reflection_scene(bool wall_on_lit_side = false)
{
    libvgcode::GCodeInputData data;
    constexpr float bead_width = 0.45f;
    constexpr float layer_height = 0.20f;

    auto add_line = [&](libvgcode::Vec3 from, libvgcode::Vec3 to,
                        libvgcode::EGCodeExtrusionRole role) {
        libvgcode::PathVertex hop = extrude_vertex(from, layer_height, bead_width);
        hop.type = libvgcode::EMoveType::Travel;
        hop.role = role;
        data.vertices.push_back(hop);
        libvgcode::PathVertex mid = extrude_vertex({
            0.5f * (from[0] + to[0]),
            0.5f * (from[1] + to[1]),
            0.5f * (from[2] + to[2]),
        }, layer_height, bead_width);
        mid.role = role;
        data.vertices.push_back(mid);
        libvgcode::PathVertex end = extrude_vertex(to, layer_height, bead_width);
        end.role = role;
        data.vertices.push_back(end);
    };

    // Closely packed top infill forms a continuous-looking horizontal
    // receiver without introducing a mesh or a special harness-only surface.
    for (int row = 0; row < 15; ++row) {
        const float y = -4.2f + bead_width * static_cast<float>(row);
        const bool reverse = (row & 1) != 0;
        add_line({ reverse ? 4.4f : -4.4f, y, layer_height },
                 { reverse ? -4.4f : 4.4f, y, layer_height },
                 libvgcode::EGCodeExtrusionRole::TopSolidInfill);
    }

    // A stepped skyline makes the reflected silhouette unmistakable. Three
    // adjacent bead columns give the wall enough depth for the conservative
    // depth pass while retaining normal printed-layer geometry.
    for (int layer = 0; layer < 15; ++layer) {
        const float z = layer_height * static_cast<float>(layer + 1);
        const float half_width = layer < 9 ? 3.8f : (layer < 12 ? 2.7f : 1.5f);
        for (int depth = 0; depth < 3; ++depth) {
            const float wall_y = wall_on_lit_side ? -2.35f : 2.35f;
            const float y = wall_y + bead_width * static_cast<float>(depth);
            add_line({ -half_width, y, z }, { half_width, y, z },
                     libvgcode::EGCodeExtrusionRole::ExternalPerimeter);
        }
    }

    return data;
}

inline void render_top_reflection_preview(const std::filesystem::path& output_path,
                                          const std::filesystem::path& baseline_output_path,
                                          int width = 1280, int height = 900)
{
    const libvgcode::GCodeInputData path = make_top_reflection_scene();
    const libvgcode::Vec3 center = { 0.f, -0.15f, 0.65f };
    const libvgcode::Vec3 eye = { 5.8f, -9.5f, 5.6f };

    RenderOptions opts;
    opts.width = width;
    opts.height = height;
    opts.screen_space_reflection = true;
    opts.screen_space_reflection_strength = 0.72f;
    opts.surface_grain = false;
    render_preview_png(output_path, path, eye, center, opts);
    opts.screen_space_reflection = false;
    render_preview_png(baseline_output_path, path, eye, center, opts);
}

inline void verify_retract_marker_visibility()
{
    const libvgcode::GCodeInputData path = make_retract_marker_path();
    const libvgcode::Vec3 center = { 0.f, 0.f, 0.05f };
    const libvgcode::Vec3 eye = { 1.1f, -2.4f, 1.35f };
    RenderOptions opts;
    opts.width = 640;
    opts.height = 480;
    opts.show_retractions = true;
    opts.show_extrusions = false;
    const std::vector<uint8_t> image = render_preview_rgba(path, eye, center, opts);

    size_t visible_pixels = 0;
    constexpr std::array<uint8_t, 3> clear_color = { 46, 46, 51 };
    for (size_t i = 0; i < image.size(); i += 4) {
        const bool differs_from_clear = std::abs(int(image[i]) - int(clear_color[0])) > 8 ||
                                        std::abs(int(image[i + 1]) - int(clear_color[1])) > 8 ||
                                        std::abs(int(image[i + 2]) - int(clear_color[2])) > 8;
        visible_pixels += differs_from_clear ? 1 : 0;
    }
    if (visible_pixels < 400)
        throw std::runtime_error("retract marker did not produce visible outward-facing geometry");
}

struct ImageDifference
{
    size_t changed_pixels{ 0 };
    uint8_t max_channel_delta{ 0 };
    double mean_channel_delta{ 0.0 };
};

inline ImageDifference compare_rgba(const std::vector<uint8_t>& expected, const std::vector<uint8_t>& actual)
{
    if (expected.size() != actual.size() || expected.size() % 4 != 0)
        throw std::runtime_error("cannot compare differently sized RGBA images");

    ImageDifference difference;
    uint64_t total_delta = 0;
    for (size_t i = 0; i < expected.size(); i += 4) {
        bool changed = false;
        for (size_t channel = 0; channel < 4; ++channel) {
            const uint8_t delta = static_cast<uint8_t>(std::abs(int(expected[i + channel]) - int(actual[i + channel])));
            difference.max_channel_delta = std::max(difference.max_channel_delta, delta);
            total_delta += delta;
            changed = changed || delta != 0;
        }
        difference.changed_pixels += changed ? 1 : 0;
    }
    difference.mean_channel_delta = static_cast<double>(total_delta) / expected.size();
    return difference;
}

// --- Shading match: bring the fast/vanilla preview and the raymarch preview
// closer to the same look. The two use structurally different lighting
// models (classic Phong w/ per-color specular tint vs Blinn-Phong w/
// white-tinted specular + rim/backlight/window-reflection terms the vanilla
// renderer lacks entirely), so this is an empirical best-fit search over each
// renderer's four shared-shape Phong scalars (ambient/diffuse/specular/
// shininess), not an exact algebraic match. backlight/rim/window_reflection
// are forced off during matching since the vanilla renderer has no equivalent
// term to match them against.

struct ShadingTestScene
{
    libvgcode::Color color;
    float eye_height_mult;
    float eye_dist_mult;
};

// Three camera elevations (steep/oblique/grazing) x three bead colors
// (saturated orange, saturated blue, near-white) so the search can't
// overfit to one lighting angle or one color's gamut.
inline std::vector<ShadingTestScene> shading_test_scenes()
{
    return {
        { { 230, 120, 40 }, 6.0f, 3.0f },
        { { 230, 120, 40 }, 3.0f, 7.0f },
        { { 230, 120, 40 }, 0.6f, 9.0f },
        { { 60, 110, 220 }, 6.0f, 3.0f },
        { { 60, 110, 220 }, 3.0f, 7.0f },
        { { 60, 110, 220 }, 0.6f, 9.0f },
        { { 210, 210, 210 }, 6.0f, 3.0f },
        { { 210, 210, 210 }, 3.0f, 7.0f },
        { { 210, 210, 210 }, 0.6f, 9.0f },
    };
}

inline libvgcode::GCodeInputData make_shading_test_path(const libvgcode::Color& color)
{
    libvgcode::GCodeInputData data = make_gentle_arc_path(12);
    data.tools_colors = { color };
    return data;
}

inline void frame_shading_scene(const libvgcode::GCodeInputData& path, float height_mult, float dist_mult,
                                libvgcode::Vec3& eye, libvgcode::Vec3& center)
{
    const libvgcode::PathVertex& mid_v = path.vertices[path.vertices.size() / 2];
    center = { mid_v.position[0], mid_v.position[1], extrusion_render_z(mid_v) };
    const libvgcode::Vec3 radial = normalize({ mid_v.position[0], mid_v.position[1], 0.f });
    const float bead = std::max(0.5f * mid_v.width, 0.5f * mid_v.height);
    eye = {
        center[0] + radial[0] * bead * dist_mult,
        center[1] + radial[1] * bead * dist_mult,
        center[2] + bead * height_mult,
    };
}

struct ShadingCandidate
{
    float ambient;
    float diffuse;
    float specular;
    float shininess;
};

// Current raymarch defaults ("my current ray settings") and the fast/vanilla
// preview's faithful-port defaults, as tunable-candidate structs.
inline ShadingCandidate raymarch_default_candidate() { return { 0.15f, 0.65f, 0.3f, 110.0f }; }
inline ShadingCandidate fast_default_candidate() { return { 0.45f, 0.6f, 0.6f, 20.0f }; }

// Aggregate mean-channel-delta across all shading_test_scenes() between a
// raymarch render (candidate `ray` params) and a fast-preview render
// (candidate `fast` params) of the same scene/camera.
inline double score_shading_match(const ShadingCandidate& ray, const ShadingCandidate& fast,
                                  int width = 320, int height = 240)
{
    double total = 0.0;
    for (const ShadingTestScene& scene : shading_test_scenes()) {
        const libvgcode::GCodeInputData path = make_shading_test_path(scene.color);
        libvgcode::Vec3 eye{};
        libvgcode::Vec3 center{};
        frame_shading_scene(path, scene.eye_height_mult, scene.eye_dist_mult, eye, center);

        RenderOptions ray_opts;
        ray_opts.width = width;
        ray_opts.height = height;
        ray_opts.ambient = ray.ambient;
        ray_opts.diffuse = ray.diffuse;
        ray_opts.specular = ray.specular;
        ray_opts.shininess = ray.shininess;
        ray_opts.backlight = 0.f;
        ray_opts.rim = 0.f;
        ray_opts.window_reflection = false;

        RenderOptions fast_opts = ray_opts;
        fast_opts.fast_preview = true;
        fast_opts.fast_ambient = fast.ambient;
        fast_opts.fast_diffuse = fast.diffuse;
        fast_opts.fast_specular = fast.specular;
        fast_opts.fast_shininess = fast.shininess;

        const std::vector<uint8_t> ray_img = render_preview_rgba(path, eye, center, ray_opts);
        const std::vector<uint8_t> fast_img = render_preview_rgba(path, eye, center, fast_opts);
        total += compare_rgba(ray_img, fast_img).mean_channel_delta;
    }
    return total;
}

// Coordinate descent over the 4 ShadingCandidate scalars: cheap and
// sufficient here since each scoring call is itself an 18-render aggregate
// (9 scenes x 2 renderers) and a full grid over 4 dimensions would be
// prohibitively slow.
inline ShadingCandidate coordinate_descent_shading(
    const std::function<double(const ShadingCandidate&)>& score_fn,
    ShadingCandidate start, const ShadingCandidate& lo, const ShadingCandidate& hi,
    int steps_per_param, int passes, double* out_best_score = nullptr)
{
    float ShadingCandidate::* fields[4] = {
        &ShadingCandidate::ambient, &ShadingCandidate::diffuse,
        &ShadingCandidate::specular, &ShadingCandidate::shininess
    };
    const float lo_v[4] = { lo.ambient, lo.diffuse, lo.specular, lo.shininess };
    const float hi_v[4] = { hi.ambient, hi.diffuse, hi.specular, hi.shininess };

    ShadingCandidate best = start;
    double best_score = score_fn(best);
    for (int pass = 0; pass < passes; ++pass) {
        for (int p = 0; p < 4; ++p) {
            for (int s = 0; s < steps_per_param; ++s) {
                const float t = steps_per_param == 1 ? 0.f : static_cast<float>(s) / static_cast<float>(steps_per_param - 1);
                ShadingCandidate cand = best;
                cand.*fields[p] = lo_v[p] + t * (hi_v[p] - lo_v[p]);
                const double sc = score_fn(cand);
                if (sc < best_score) {
                    best_score = sc;
                    best = cand;
                }
            }
        }
    }
    if (out_best_score)
        *out_best_score = best_score;
    return best;
}

struct ShadingMatchResult
{
    ShadingCandidate ray;
    ShadingCandidate fast;
    double baseline_score{ 0.0 };
    double matched_score{ 0.0 };
};

// Direction A: hold the raymarch renderer at its current defaults, search the
// fast/vanilla renderer's 4 scalars to look as close to it as possible.
inline ShadingMatchResult match_fast_to_raymarch()
{
    const ShadingCandidate ray = raymarch_default_candidate();
    const ShadingCandidate fast_start = fast_default_candidate();
    const ShadingCandidate lo{ 0.0f, 0.0f, 0.0f, 4.0f };
    const ShadingCandidate hi{ 0.6f, 1.2f, 0.6f, 200.0f };

    ShadingMatchResult result;
    result.ray = ray;
    result.baseline_score = score_shading_match(ray, fast_start);
    result.fast = coordinate_descent_shading(
        [&](const ShadingCandidate& fast) { return score_shading_match(ray, fast); },
        fast_start, lo, hi, 9, 2, &result.matched_score);
    return result;
}

// Direction B: hold the fast/vanilla renderer at its faithful-port defaults,
// search the raymarch renderer's 4 scalars to look as close to it as possible.
inline ShadingMatchResult match_raymarch_to_fast()
{
    const ShadingCandidate fast = fast_default_candidate();
    const ShadingCandidate ray_start = raymarch_default_candidate();
    const ShadingCandidate lo{ 0.0f, 0.0f, 0.0f, 4.0f };
    const ShadingCandidate hi{ 0.6f, 1.2f, 1.0f, 200.0f };

    ShadingMatchResult result;
    result.fast = fast;
    result.baseline_score = score_shading_match(ray_start, fast);
    result.ray = coordinate_descent_shading(
        [&](const ShadingCandidate& ray) { return score_shading_match(ray, fast); },
        ray_start, lo, hi, 9, 2, &result.matched_score);
    return result;
}

// Dumps side-by-side comparison PNGs for one representative scene at full
// resolution: default-vs-default (baseline mismatch), then each direction's
// matched candidate against the other renderer's default.
inline void dump_shading_match_scenes(const std::filesystem::path& output_dir,
                                      const ShadingMatchResult& a_result,
                                      const ShadingMatchResult& b_result)
{
    std::filesystem::create_directories(output_dir);
    const ShadingTestScene scene = shading_test_scenes()[1]; // oblique orange
    const libvgcode::GCodeInputData path = make_shading_test_path(scene.color);
    libvgcode::Vec3 eye{};
    libvgcode::Vec3 center{};
    frame_shading_scene(path, scene.eye_height_mult, scene.eye_dist_mult, eye, center);

    auto render_pair = [&](const std::filesystem::path& ray_path, const std::filesystem::path& fast_path,
                           const ShadingCandidate& ray, const ShadingCandidate& fast) {
        RenderOptions ray_opts;
        ray_opts.width = 960;
        ray_opts.height = 720;
        ray_opts.ambient = ray.ambient;
        ray_opts.diffuse = ray.diffuse;
        ray_opts.specular = ray.specular;
        ray_opts.shininess = ray.shininess;
        ray_opts.backlight = 0.f;
        ray_opts.rim = 0.f;
        ray_opts.window_reflection = false;
        render_preview_png(ray_path, path, eye, center, ray_opts);

        RenderOptions fast_opts = ray_opts;
        fast_opts.fast_preview = true;
        fast_opts.fast_ambient = fast.ambient;
        fast_opts.fast_diffuse = fast.diffuse;
        fast_opts.fast_specular = fast.specular;
        fast_opts.fast_shininess = fast.shininess;
        render_preview_png(fast_path, path, eye, center, fast_opts);
    };

    render_pair(output_dir / "shading_baseline_ray.png", output_dir / "shading_baseline_fast.png",
               raymarch_default_candidate(), fast_default_candidate());
    render_pair(output_dir / "shading_a_ray.png", output_dir / "shading_a_fast_matched.png",
               a_result.ray, a_result.fast);
    render_pair(output_dir / "shading_b_ray_matched.png", output_dir / "shading_b_fast.png",
               b_result.ray, b_result.fast);
}

// Tight proxy boxes are an optimization only. Their result must agree with
// the parent polyline SDF; otherwise the local per-edge cap surface becomes a
// fish-scale seam at every G-code edge. The gentle arc stays within one
// parent chunk while exercising many differently oriented edge proxies.
inline ImageDifference compare_tight_proxy_to_parent_chunk()
{
    const libvgcode::GCodeInputData path = make_gentle_arc_path(12);
    const libvgcode::PathVertex& mid_v = path.vertices[path.vertices.size() / 2];
    const libvgcode::Vec3 center = { mid_v.position[0], mid_v.position[1], extrusion_render_z(mid_v) };
    const libvgcode::Vec3 radial = normalize({ mid_v.position[0], mid_v.position[1], 0.f });
    const float bead = std::max(0.5f * mid_v.width, 0.5f * mid_v.height);
    const libvgcode::Vec3 eye = {
        center[0] + radial[0] * bead * 7.f,
        center[1] + radial[1] * bead * 7.f,
        center[2] + bead * 3.f,
    };

    RenderOptions opts;
    opts.width = 768;
    opts.height = 576;
    opts.max_chunk_vertices = 24;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    // Exercise the per-vertex first-seen-colour rank texture and its shader
    // branch in both parent-SDF and tight-proxy paths.
    opts.overlap = libvgcode::EExtrusionOverlap::NewOnTop;
    opts.tight_proxy = false;
    const std::vector<uint8_t> parent = render_preview_rgba(path, eye, center, opts);
    opts.tight_proxy = true;
    return compare_rgba(parent, render_preview_rgba(path, eye, center, opts));
}

// The mouse inspector must report the same parent chunks that are submitted
// to the GPU. Exercise the one-edge slider floor, then rebuild the exact same
// G-code as a single curved parent chunk. This protects the diagnostic API
// from drifting away from the renderer's real chunking or tight-proxy list.
inline void verify_chunk_debug_inspector()
{
    GlContext ctx(64, 64);
    compile_libvgcode_shaders();

    libvgcode::Viewer viewer;
    const char* version = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    viewer.init(version ? version : "3.2");

    libvgcode::ExtrusionRenderSettings settings;
    settings.max_chunk_vertices = 1;
    settings.tight_proxy = true;
    viewer.set_extrusion_render_settings(settings);
    libvgcode::GCodeInputData path = make_gentle_arc_path(12);
    viewer.load(std::move(path));

    libvgcode::ExtrusionChunkDebugInfo one_edge;
    if (!viewer.get_extrusion_chunk_debug_info(0, one_edge) ||
        one_edge.source_edges != libvgcode::Interval{ 0, 0 } ||
        one_edge.core_vertex_count != 2 || one_edge.sdf_vertex_count < 2 ||
        one_edge.tight_proxy_count != 1 || one_edge.coalesced_straight_run) {
        viewer.shutdown();
        throw std::runtime_error("single-edge chunk inspector metadata is incorrect");
    }

    settings.max_chunk_vertices = 24;
    viewer.set_extrusion_render_settings(settings);
    libvgcode::ExtrusionChunkDebugInfo merged;
    if (!viewer.get_extrusion_chunk_debug_info(6, merged) ||
        merged.source_edges[0] > 6 || merged.source_edges[1] < 6 ||
        merged.core_vertex_count <= 2 || merged.sdf_vertex_count < merged.core_vertex_count ||
        merged.tight_proxy_count != merged.core_vertex_count - 1 ||
        merged.coalesced_straight_run) {
        viewer.shutdown();
        throw std::runtime_error("merged chunk inspector metadata is incorrect");
    }

    settings.individual_edge_sdf = true;
    viewer.set_extrusion_render_settings(settings);
    libvgcode::ExtrusionChunkDebugInfo individual;
    if (!viewer.get_extrusion_chunk_debug_info(6, individual) ||
        individual.source_edges != libvgcode::Interval{ 6, 6 } ||
        individual.core_vertex_count != 2 || individual.sdf_vertex_count != 2 ||
        individual.tight_proxy_count != 1 || individual.coalesced_straight_run) {
        viewer.shutdown();
        throw std::runtime_error("individual-edge SDF metadata is incorrect");
    }

    settings.individual_edge_sdf = false;
    settings.skinny_chunk_sdf = true;
    viewer.set_extrusion_render_settings(settings);
    libvgcode::ExtrusionChunkDebugInfo skinny;
    if (!viewer.get_extrusion_chunk_debug_info(6, skinny) ||
        skinny.source_edges[0] > 6 || skinny.source_edges[1] < 6 ||
        skinny.core_vertex_count < 2 || skinny.sdf_vertex_count != skinny.core_vertex_count ||
        skinny.tight_proxy_count != skinny.core_vertex_count - 1 || skinny.coalesced_straight_run) {
        viewer.shutdown();
        throw std::runtime_error("skinny chunk SDF metadata is incorrect");
    }

    // This is the exact ID consumed by the renderer's diagnostics uniform;
    // clearing it must also be a valid public call.
    viewer.set_debug_highlighted_chunk(skinny.render_start);
    viewer.set_debug_highlighted_chunk(size_t(-1));
    viewer.shutdown();
}

// The cheap global diamond prepass is permitted to remove hidden work only.
// Exercise stacked, overlapping extrusion from both an oblique and a nearly
// top-down ray direction by comparing it to the same SDF renderer with that
// guard disabled. This catches a diamond that accidentally reaches outside a
// detailed bead and hides a visible rounded shoulder.
inline libvgcode::GCodeInputData make_dense_block_path(int layers, float size, float spacing, float layer_h, int turns);

inline ImageDifference compare_progressive_to_single_pass()
{
    const libvgcode::GCodeInputData path = make_dense_block_path(4, 6.f, 0.5f, 0.2f, 8);
    const libvgcode::Vec3 center = { 0.f, 0.f, 0.4f };
    const libvgcode::Vec3 eye = { 8.f, -10.f, 9.f };
    RenderOptions opts;
    opts.width = 480;
    opts.height = 360;
    opts.max_chunk_vertices = 8;
    opts.skinny_chunk_sdf = true;
    const std::vector<uint8_t> single_pass = render_preview_rgba(path, eye, center, opts);
    opts.progressive_batch_size = 7;
    return compare_rgba(single_pass, render_preview_rgba(path, eye, center, opts));
}

inline ImageDifference compare_inner_core_depth_to_baseline()
{
    const libvgcode::GCodeInputData path = make_dense_block_path(18, 18.f, 0.32f, 0.2f, 24);
    RenderOptions opts;
    opts.width = 960;
    opts.height = 720;
    opts.max_chunk_vertices = 8;
    opts.tight_proxy = true;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    const libvgcode::Vec3 center = { 0.f, 0.f, 1.8f };
    const libvgcode::Vec3 eye = { 13.f, -16.f, 18.f };

    opts.inner_core_depth_guard = false;
    const std::vector<uint8_t> baseline = render_preview_rgba(path, eye, center, opts);
    opts.inner_core_depth_guard = true;
    return compare_rgba(baseline, render_preview_rgba(path, eye, center, opts));
}

// Dumps baseline.png (guard off), guarded.png (guard on), and a red-on-black
// diff.png highlighting every differing pixel, using the exact scene/camera
// from compare_inner_core_depth_to_baseline. For visually inspecting *where*
// a containment violation shows up, not just how many pixels it covers.
inline void dump_inner_core_depth_diff(const std::filesystem::path& output_dir)
{
    const libvgcode::GCodeInputData path = make_dense_block_path(18, 18.f, 0.32f, 0.2f, 24);
    RenderOptions opts;
    opts.width = 960;
    opts.height = 720;
    opts.max_chunk_vertices = 8;
    opts.tight_proxy = true;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    const libvgcode::Vec3 center = { 0.f, 0.f, 1.8f };
    const libvgcode::Vec3 eye = { 13.f, -16.f, 18.f };

    opts.inner_core_depth_guard = false;
    const std::vector<uint8_t> baseline = render_preview_rgba(path, eye, center, opts);
    opts.inner_core_depth_guard = true;
    const std::vector<uint8_t> guarded = render_preview_rgba(path, eye, center, opts);

    std::vector<uint8_t> diff(baseline.size(), 0);
    size_t changed = 0;
    for (size_t i = 0; i < baseline.size(); i += 4) {
        bool differs = false;
        for (size_t c = 0; c < 3; ++c) {
            if (std::abs(int(baseline[i + c]) - int(guarded[i + c])) > 2)
                differs = true;
        }
        if (differs) {
            diff[i] = 255;
            diff[i + 1] = 0;
            diff[i + 2] = 0;
            diff[i + 3] = 255;
            ++changed;
        } else {
            diff[i] = baseline[i] / 4;
            diff[i + 1] = baseline[i + 1] / 4;
            diff[i + 2] = baseline[i + 2] / 4;
            diff[i + 3] = 255;
        }
    }

    write_png_rgba(output_dir / "inner_core_baseline.png", opts.width, opts.height, baseline);
    write_png_rgba(output_dir / "inner_core_guarded.png", opts.width, opts.height, guarded);
    write_png_rgba(output_dir / "inner_core_diff.png", opts.width, opts.height, diff);
    std::printf("changed pixels: %zu\n", changed);
}

// Mean luminance of pixels brighter than the clear color — coverage-sensitive,
// so LOD thinning/darkening shows up as a lower value.
inline double mean_lit_luminance(const std::vector<uint8_t>& rgba, double& lit_fraction)
{
    const double background_lum = 60.0; // clear color ~(46,46,51)
    double sum = 0.0;
    size_t lit = 0;
    const size_t count = rgba.size() / 4;
    for (size_t i = 0; i < count; ++i) {
        const double lum = 0.2126 * rgba[4 * i] + 0.7152 * rgba[4 * i + 1] + 0.0722 * rgba[4 * i + 2];
        if (lum > background_lum) {
            sum += lum;
            ++lit;
        }
    }
    lit_fraction = count > 0 ? static_cast<double>(lit) / count : 0.0;
    return lit > 0 ? sum / lit : 0.0;
}

inline void render_l_corner_preview(const std::filesystem::path& output_path,
                                   int width = 1280,
                                   int height = 960)
{
    const libvgcode::GCodeInputData path = make_l_corner_path();
    libvgcode::Vec3 eye;
    libvgcode::Vec3 center;
    frame_xy_corner(path.vertices[1], 1.f, 1.f, eye, center);
    RenderOptions opts;
    opts.width  = width;
    opts.height = height;
    render_preview_png(output_path, path, eye, center, opts);
}

inline void render_arc_preview(const std::filesystem::path& output_path,
                               int width = 1280,
                               int height = 960)
{
    const libvgcode::GCodeInputData path = make_gentle_arc_path();
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const float half_w = 0.5f * mid_v.width * 1.f;
    const float half_h = 0.5f * mid_v.height * 1.f;
    const float bead   = std::max(half_w, half_h);
    const float dist   = bead * 28.f;

    const libvgcode::Vec3 center = {
        mid_v.position[0],
        mid_v.position[1],
        extrusion_render_z(mid_v),
    };
    const libvgcode::Vec3 radial = normalize({
        mid_v.position[0],
        mid_v.position[1],
        0.f,
    });
    const libvgcode::Vec3 eye = {
        center[0] + radial[0] * dist,
        center[1] + radial[1] * dist,
        center[2] + dist * 0.45f,
    };

    RenderOptions opts;
    opts.width  = width;
    opts.height = height;
    render_preview_png(output_path, path, eye, center, opts);
}

// Same gentle arc, but matching the app bug report's exact settings: Squeeze,
// max_chunk_vertices=2 (every vertex is a chunk boundary — single-edge
// chunks, the tightest possible), raymarch_steps=16. Closer camera than
// render_arc_preview to inspect the silhouette/edge detail.
inline void render_arc_tight_chunk_preview(const std::filesystem::path& output_path,
                                           int width = 1280,
                                           int height = 960)
{
    const libvgcode::GCodeInputData path = make_gentle_arc_path();
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const float bead = std::max(0.5f * mid_v.width, 0.5f * mid_v.height);
    const float dist = bead * 4.f;

    const libvgcode::Vec3 center = {
        mid_v.position[0],
        mid_v.position[1],
        extrusion_render_z(mid_v),
    };
    const libvgcode::Vec3 radial = normalize({ mid_v.position[0], mid_v.position[1], 0.f });
    const libvgcode::Vec3 eye = {
        center[0] + radial[0] * dist,
        center[1] + radial[1] * dist,
        center[2] + dist * 0.45f,
    };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 16;
    opts.max_chunk_vertices = 2;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// Camera almost parallel to a long straight bead — grazing-angle repro.
// Dropouts show as the bead thinning / breaking up toward the far end.
inline void render_grazing_preview(const std::filesystem::path& output_path,
                                   int width = 1280,
                                   int height = 960)
{
    const libvgcode::GCodeInputData path = make_long_straight_path();
    const libvgcode::PathVertex& near_v = path.vertices.back();
    const libvgcode::PathVertex& far_v  = path.vertices.front();

    const libvgcode::Vec3 center = {
        far_v.position[0] + 10.f,
        far_v.position[1],
        extrusion_render_z(far_v),
    };
    // Eye just past the near end, barely above the bead top and off to the
    // side, sighting down the line.
    const libvgcode::Vec3 eye = {
        near_v.position[0] + 8.f,
        near_v.position[1] + 0.9f,
        extrusion_render_z(near_v) + 0.6f,
    };

    // px_per_mm enables the pixel-scaled near-miss acceptance, as in the app
    // (GCodeViewer sets it every frame); LOD stays off.
    RenderOptions opts;
    opts.width      = width;
    opts.height     = height;
    opts.px_per_mm  = 25.f;
    render_preview_png(output_path, path, eye, center, opts);
}

// Same arc scene/camera as render_arc_preview with LOD forced on, for a
// side-by-side check that LOD does not thin or darken the beads.
inline void render_arc_lod_preview(const std::filesystem::path& output_path,
                                   int width = 1280,
                                   int height = 960)
{
    const libvgcode::GCodeInputData path = make_gentle_arc_path();
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const float bead = std::max(0.5f * mid_v.width, 0.5f * mid_v.height);
    const float dist = bead * 28.f;

    const libvgcode::Vec3 center = {
        mid_v.position[0],
        mid_v.position[1],
        extrusion_render_z(mid_v),
    };
    const libvgcode::Vec3 radial = normalize({
        mid_v.position[0],
        mid_v.position[1],
        0.f,
    });
    const libvgcode::Vec3 eye = {
        center[0] + radial[0] * dist,
        center[1] + radial[1] * dist,
        center[2] + dist * 0.45f,
    };

    // Threshold far above any real bead size forces the LOD path everywhere;
    // px_per_mm ~20 → 0.45 mm bead ≈ 9 px.
    RenderOptions opts;
    opts.width           = width;
    opts.height          = height;
    opts.lod_min_bead_px = 1.0e6f;
    opts.px_per_mm       = 20.f;
    render_preview_png(output_path, path, eye, center, opts);
}

// Zigzag with every joint above the chunk-split angle (20°): each edge becomes
// its own chunk, so every vertex is a chunk junction where two chunks draw the
// identical end hemisphere. Reproduces the "fish-scale puck" depth artifact.
inline libvgcode::GCodeInputData make_zigzag_path(int segments = 16,
                                                  float seg_len = 2.5f,
                                                  float half_angle_deg = 15.f)
{
    // GCodeProcessor emits a DUPLICATE vertex at nearly every G1 boundary —
    // reproduce that here (zero-length edges) or the scene lies about real data.
    libvgcode::GCodeInputData data;
    data.vertices.reserve(2 * static_cast<size_t>(segments) + 1);
    const float a = half_angle_deg * libvgcode::PI / 180.f;
    float x = -0.5f * static_cast<float>(segments) * seg_len * std::cos(a);
    float y = 0.f;
    data.vertices.push_back(extrude_vertex({ x, y, 0.f }));
    for (int i = 0; i < segments; ++i) {
        const float dir = (i % 2 == 0) ? a : -a;
        x += seg_len * std::cos(dir);
        y += seg_len * std::sin(dir);
        data.vertices.push_back(extrude_vertex({ x, y, 0.f }));
        data.vertices.push_back(extrude_vertex({ x, y, 0.f })); // g-code boundary duplicate
    }
    return data;
}

// Close view from above — pre-fix, the junction caps "fish-scale" over the
// neighboring segment cylinders instead of blending seamlessly.
inline void render_zigzag_preview(const std::filesystem::path& output_path,
                                  int width = 1280,
                                  int height = 960)
{
    const libvgcode::GCodeInputData path = make_zigzag_path();
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const libvgcode::Vec3 center = {
        mid_v.position[0],
        mid_v.position[1],
        extrusion_render_z(mid_v),
    };
    const libvgcode::Vec3 eye = {
        center[0] + 2.f,
        center[1] - 8.f,
        center[2] + 10.f,
    };

    RenderOptions opts;
    opts.width      = width;
    opts.height     = height;
    opts.px_per_mm  = 60.f;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// Near-reversal joints stress the bisector span clips: an unstable ownership
// plane can discard most or all of one neighboring chunk.
inline void render_acute_transition_preview(const std::filesystem::path& output_path,
                                            int width = 1280,
                                            int height = 960)
{
    const libvgcode::GCodeInputData path = make_zigzag_path(12, 3.f, 82.f);
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];
    const libvgcode::Vec3 center = { mid_v.position[0], mid_v.position[1], extrusion_render_z(mid_v) };
    const libvgcode::Vec3 eye    = { center[0] + 1.f, center[1] - 8.f, center[2] + 10.f };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 16;
    opts.max_chunk_vertices = 4;
    opts.px_per_mm          = 80.f;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// Straight line forced into many chunks (max 6 verts) viewed at a shallow
// angle along its length — reproduces per-chunk-boundary dimples/holes seen
// on top surfaces in the app.
inline void render_chunked_line_preview(const std::filesystem::path& output_path,
                                        int width = 1280,
                                        int height = 960)
{
    const libvgcode::GCodeInputData path = make_long_straight_path(30, 30.f);
    const libvgcode::PathVertex& near_v = path.vertices.back();
    const libvgcode::PathVertex& far_v  = path.vertices.front();

    const libvgcode::Vec3 center = {
        far_v.position[0] + 12.f,
        far_v.position[1],
        extrusion_render_z(far_v),
    };
    // Shallow view along the line, slightly off axis — like looking across a
    // top surface in the app.
    const libvgcode::Vec3 eye = {
        near_v.position[0] + 6.f,
        near_v.position[1] + 2.5f,
        extrusion_render_z(near_v) + 3.5f,
    };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 13;   // match the app screenshot
    opts.max_chunk_vertices = 6;    // boundary every 5 edges
    opts.px_per_mm          = 40.f;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// Same multi-chunk straight line, but viewed top-down/oblique across its
// length (like the app's print preview camera) instead of grazing along it —
// all chunk boundaries sit side-by-side across the frame, at a scale close
// to what a real infill/wall line looks like on screen.
inline void render_chunk_row_preview(const std::filesystem::path& output_path,
                                     int width = 1280,
                                     int height = 960)
{
    const libvgcode::GCodeInputData path = make_long_straight_path(30, 12.f);
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const libvgcode::Vec3 center = { mid_v.position[0], mid_v.position[1], extrusion_render_z(mid_v) };
    const libvgcode::Vec3 eye    = { center[0], center[1] - 4.f, center[2] + 3.f };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 6;
    opts.max_chunk_vertices = 6;    // boundary every 5 edges -> 6 chunks across 12mm
    opts.px_per_mm          = 90.f;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// Same straight line as render_chunk_row_preview, but with max_chunk_vertices
// pushed to its floor (single-edge chunks) and debug_chunk_tint on: every
// second chunk instance should read visibly darker, giving a direct visual
// check that both the "chunk down to 1" slider and the debug tint reach the
// shader correctly.
inline void render_chunk_debug_tint_preview(const std::filesystem::path& output_path,
                                             int width = 1280,
                                             int height = 960)
{
    const libvgcode::GCodeInputData path = make_long_straight_path(30, 12.f);
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const libvgcode::Vec3 center = { mid_v.position[0], mid_v.position[1], extrusion_render_z(mid_v) };
    const libvgcode::Vec3 eye    = { center[0], center[1] - 4.f, center[2] + 3.f };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 6;
    opts.max_chunk_vertices = 1;    // single-edge chunks -> one tint stripe per edge
    opts.px_per_mm          = 90.f;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    opts.debug_chunk_tint   = true;
    render_preview_png(output_path, path, eye, center, opts);
}

// Arachne-style ring: closed circle with the extrusion width oscillating per
// vertex. Constant-radius edges render width steps as "fish scale" seams at
// every joint; tapered edges must render it seamlessly.
inline libvgcode::GCodeInputData make_variable_width_ring(int segments = 48,
                                                          float radius = 8.f)
{
    libvgcode::GCodeInputData data;
    data.vertices.reserve(static_cast<size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const float a = 2.f * libvgcode::PI * static_cast<float>(i % segments) / static_cast<float>(segments);
        const float w = 0.45f + 0.25f * std::sin(a * 5.f);
        data.vertices.push_back(extrude_vertex({ radius * std::cos(a), radius * std::sin(a), 0.f }, 0.2f, w));
    }
    return data;
}

inline void render_variable_width_preview(const std::filesystem::path& output_path,
                                          int width = 1280,
                                          int height = 960)
{
    const libvgcode::GCodeInputData path = make_variable_width_ring();

    const libvgcode::Vec3 center = { 0.f, 0.f, -0.1f };
    const libvgcode::Vec3 eye    = { 2.f, -14.f, 12.f };

    RenderOptions opts;
    opts.width      = width;
    opts.height     = height;
    opts.px_per_mm  = 55.f;
    render_preview_png(output_path, path, eye, center, opts);
}

// Arachne support-interface patch: parallel lines whose width swings per
// vertex (0.38..0.68, as real LINE_WIDTH logs show), short edges, g-code
// boundary duplicates. Real prints show artifacts concentrated on these
// surfaces; constant-width scenes cannot reproduce them.
inline libvgcode::GCodeInputData make_var_width_field_path(int lines = 14,
                                                           float line_length = 16.f,
                                                           float spacing = 0.55f)
{
    libvgcode::GCodeInputData data;
    const int edges_per_line = 20;
    for (int l = 0; l < lines; ++l) {
        const float y  = static_cast<float>(l) * spacing;
        const float x0 = (l % 2 == 0) ? -0.5f * line_length : 0.5f * line_length;
        const float dx = (l % 2 == 0) ? line_length : -line_length;
        libvgcode::PathVertex hop = extrude_vertex({ x0, y, 0.f });
        hop.type = libvgcode::EMoveType::Travel;
        data.vertices.push_back(hop);
        for (int e = 1; e <= edges_per_line; ++e) {
            const float t = static_cast<float>(e) / static_cast<float>(edges_per_line);
            // Per-vertex width wobble, different phase per line.
            const float w = 0.53f + 0.15f * std::sin(t * 19.f + static_cast<float>(l) * 2.1f);
            const libvgcode::Vec3 p = { x0 + dx * t, y, 0.f };
            data.vertices.push_back(extrude_vertex(p, 0.2f, w));
            if (e < edges_per_line)
                data.vertices.push_back(extrude_vertex(p, 0.2f, w)); // g-code boundary duplicate
        }
    }
    return data;
}

// Oblique app-like view (~40 deg elevation) at app-like settings.
inline void render_var_width_field_preview(const std::filesystem::path& output_path,
                                           int width = 1280,
                                           int height = 960)
{
    const libvgcode::GCodeInputData path = make_var_width_field_path();

    const libvgcode::Vec3 center = { 0.f, 3.5f, 0.f };
    const libvgcode::Vec3 eye    = { 3.f, -4.5f, 7.f };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 16;   // app default
    opts.max_chunk_vertices = 14;   // matches the app bug report
    opts.px_per_mm          = 90.f;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// Minimal OrcaSlicer G-code loader (G90 abs XY / M83 rel E assumed): parses
// G0/G1 moves plus the "; FEATURE:", "; LINE_WIDTH:", "; LAYER_HEIGHT:"
// annotations. Emits a vertex PAIR per move exactly like GCodeProcessor —
// the duplicate vertex at every G1 boundary is what shreds chunks in the
// app, so real-data scenes must have them.
inline libvgcode::GCodeInputData load_gcode_paths_legacy(const std::filesystem::path& gcode_path)
{
    std::ifstream in(gcode_path);
    if (!in)
        throw std::runtime_error("cannot open gcode file: " + gcode_path.string());

    auto role_from = [](const std::string& s) {
        using R = libvgcode::EGCodeExtrusionRole;
        if (s.find("Outer wall") != std::string::npos)      return R::ExternalPerimeter;
        if (s.find("Inner wall") != std::string::npos)      return R::Perimeter;
        if (s.find("Overhang") != std::string::npos)        return R::OverhangPerimeter;
        if (s.find("Sparse infill") != std::string::npos)   return R::InternalInfill;
        if (s.find("Internal solid") != std::string::npos)  return R::SolidInfill;
        if (s.find("Top surface") != std::string::npos)     return R::TopSolidInfill;
        if (s.find("Bottom surface") != std::string::npos)  return R::SolidInfill;
        if (s.find("Bridge") != std::string::npos)          return R::BridgeInfill;
        if (s.find("Gap infill") != std::string::npos)      return R::GapFill;
        if (s.find("Brim") != std::string::npos)            return R::Skirt;
        if (s.find("Skirt") != std::string::npos)           return R::Skirt;
        if (s.find("Support") != std::string::npos)         return R::SupportMaterial;
        return R::Custom;
    };

    libvgcode::GCodeInputData data;
    float x = 0.f, y = 0.f, z = 0.f;
    float width = 0.42f, height = 0.2f;
    libvgcode::EGCodeExtrusionRole role = libvgcode::EGCodeExtrusionRole::Custom;
    uint32_t layer = 0;
    uint32_t gcode_line = 0;
    // Machine start g-code purges with G91 blocks and off-bed coordinates —
    // emit vertices only for the print body (after the first CHANGE_LAYER).
    bool in_body = false;
    bool relative_xyz = false;

    auto push_pair = [&](const libvgcode::Vec3& a, const libvgcode::Vec3& b, libvgcode::EMoveType type) {
        for (const libvgcode::Vec3& p : { a, b }) {
            libvgcode::PathVertex v;
            v.position = p;
            v.height   = (type == libvgcode::EMoveType::Extrude) ? height : 0.0f;
            v.width    = (type == libvgcode::EMoveType::Extrude) ? width : 0.0f;
            v.type     = type;
            v.role     = role;
            v.layer_id = layer;
            v.gcode_id = gcode_line;
            data.vertices.push_back(v);
        }
    };

    std::string line;
    while (std::getline(in, line)) {
        ++gcode_line;
        // Trim leading whitespace.
        size_t b = line.find_first_not_of(" \t");
        if (b == std::string::npos)
            continue;
        if (line[b] == ';') {
            const std::string c = line.substr(b);
            auto val_after = [&](const char* key) -> float {
                const size_t k = c.find(key);
                return (k == std::string::npos) ? NAN : std::strtof(c.c_str() + k + std::strlen(key), nullptr);
            };
            if (c.rfind("; FEATURE:", 0) == 0 || c.rfind(";TYPE:", 0) == 0)
                role = role_from(c);
            else if (!std::isnan(val_after("LINE_WIDTH:")))
                width = val_after("LINE_WIDTH:");
            else if (!std::isnan(val_after("LAYER_HEIGHT:")))
                height = val_after("LAYER_HEIGHT:");
            else if (c.find("CHANGE_LAYER") != std::string::npos) {
                // The first layer must remain layer 0: Layers::update()
                // requires sequential IDs beginning there. Subsequent layer
                // markers advance it normally.
                if (in_body)
                    ++layer;
                in_body = true;
            }
            continue;
        }
        if (line.compare(b, 3, "G90") == 0) { relative_xyz = false; continue; }
        if (line.compare(b, 3, "G91") == 0) { relative_xyz = true; continue; }
        if (line.compare(b, 3, "G1 ") != 0 && line.compare(b, 3, "G0 ") != 0)
            continue;
        if (relative_xyz)
            continue; // start-gcode dance; the first body move re-syncs absolute XY
        float nx = x, ny = y, nz = z, e = 0.f;
        bool has_xy = false, has_e = false;
        const char* p = line.c_str() + b + 2;
        while (*p != '\0' && *p != ';') {
            const char axis = *p;
            char* endp = nullptr;
            switch (axis) {
            case 'X': nx = std::strtof(p + 1, &endp); has_xy = true; break;
            case 'Y': ny = std::strtof(p + 1, &endp); has_xy = true; break;
            case 'Z': nz = std::strtof(p + 1, &endp); break;
            case 'E': e = std::strtof(p + 1, &endp); has_e = true; break;
            case 'F': std::strtof(p + 1, &endp); break;
            default: endp = nullptr; break;
            }
            p = (endp != nullptr) ? endp : p + 1;
            while (*p == ' ')
                ++p;
        }
        const libvgcode::Vec3 from = { x, y, z };
        const libvgcode::Vec3 to   = { nx, ny, nz };
        if (!in_body) {
            x = nx; y = ny; z = nz;
            continue;
        }
        if (has_xy && has_e && e > 0.f)
            push_pair(from, to, libvgcode::EMoveType::Extrude);
        // This harness renders extrusion geometry only. Keep the current
        // position in sync for subsequent G1 moves, but do not emit travel,
        // wipe, retract, or unretract paths into the tube renderer.
        x = nx; y = ny; z = nz;
    }
    return data;
}

// Production G-code path: the same GCodeProcessor result and libvgcode
// conversion that GCodeViewer::load_as_gcode() uses in the full application.
// This preserves move classification, dimensions, layer IDs, and option moves
// instead of trying to infer extrusion from raw G1 commands in the harness.
inline libvgcode::GCodeInputData load_gcode_paths(const std::filesystem::path& gcode_path)
{
    Slic3r::GCodeProcessor::s_IsBBLPrinter = true;
    Slic3r::GCodeProcessor processor;
    processor.process_file(gcode_path.string());

    const std::vector<std::string> tool_colors = {
        "#F44336", "#FF9800", "#FFEB3B", "#4CAF50", "#2196F3", "#9C27B0", "#FFFFFF"
    };
    libvgcode::Viewer conversion_viewer;
    return libvgcode::convert(processor.get_result(), tool_colors, {}, conversion_viewer);
}

struct GCodeSceneBounds
{
    libvgcode::Vec3 min;
    libvgcode::Vec3 max;
    libvgcode::Vec3 center;
    float           diagonal{ 1.f };
    size_t          extrusion_vertex_count{ 0 };
    size_t          layer_count{ 0 };
};

// Fit production G-code without letting a purge/prime line set the camera
// scale. All vertices remain in the renderer; only the view framing is
// trimmed. This is shared by the benchmark and screenshot scene sets.
inline GCodeSceneBounds get_gcode_scene_bounds(const libvgcode::GCodeInputData& path)
{
    GCodeSceneBounds result;
    result.min = { 1e9f, 1e9f, 1e9f };
    result.max = { -1e9f, -1e9f, -1e9f };

    std::vector<float> xs;
    std::vector<float> ys;
    xs.reserve(path.vertices.size());
    ys.reserve(path.vertices.size());
    for (const libvgcode::PathVertex& v : path.vertices) {
        result.layer_count = std::max(result.layer_count, static_cast<size_t>(v.layer_id) + 1);
        if (v.type != libvgcode::EMoveType::Extrude)
            continue;
        ++result.extrusion_vertex_count;
        xs.push_back(v.position[0]);
        ys.push_back(v.position[1]);
        for (int i = 0; i < 3; ++i) {
            result.min[i] = std::min(result.min[i], v.position[i]);
            result.max[i] = std::max(result.max[i], v.position[i]);
        }
    }
    if (result.extrusion_vertex_count == 0)
        throw std::runtime_error("G-code scene has no extrusion vertices");

    if (xs.size() >= 100) {
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());
        const size_t trim = xs.size() / 100;
        result.min[0] = xs[trim];
        result.max[0] = xs[xs.size() - 1 - trim];
        result.min[1] = ys[trim];
        result.max[1] = ys[ys.size() - 1 - trim];
    }
    result.center = {
        0.5f * (result.min[0] + result.max[0]),
        0.5f * (result.min[1] + result.max[1]),
        0.5f * (result.min[2] + result.max[2]),
    };
    const float dx = result.max[0] - result.min[0];
    const float dy = result.max[1] - result.min[1];
    result.diagonal = std::max(std::sqrt(dx * dx + dy * dy), 1.f);
    return result;
}

// Render a real G-code file from an oblique app-like viewpoint at app-default
// settings — the acceptance scene for "no lines showing through others at
// wrong depth" on production data.
inline void render_gcode_file_preview(const std::filesystem::path& gcode_path,
                                      const std::filesystem::path& output_path,
                                      int width = 1600,
                                      int height = 1200)
{
    const libvgcode::GCodeInputData path = load_gcode_paths(gcode_path);
    const GCodeSceneBounds scene = get_gcode_scene_bounds(path);
    std::printf("gcode scene: %zu vertices (%zu extrude)\n", path.vertices.size(), scene.extrusion_vertex_count);
    std::printf("gcode scene: bbox (%.2f %.2f %.2f)-(%.2f %.2f %.2f) diag %.2f\n",
                scene.min[0], scene.min[1], scene.min[2], scene.max[0], scene.max[1], scene.max[2], scene.diagonal);
    // Perspective FOV is PI*0.12 (~21.6 deg): the whole part fits at an eye
    // distance of ~2.6 diagonals.
    const libvgcode::Vec3 eye = {
        scene.center[0] + 0.02f * scene.diagonal,
        scene.center[1] - 0.02f * scene.diagonal,
        scene.center[2] + 2.6f * scene.diagonal,
    };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.raymarch_steps     = 16;   // app default
    opts.max_chunk_vertices = 24;   // app default
    opts.px_per_mm          = static_cast<float>(height) / scene.diagonal;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, scene.center, opts);
}

// Single junction filling the frame — for inspecting cap/elbow depth details.
inline void render_zigzag_closeup_preview(const std::filesystem::path& output_path,
                                          int width = 1280,
                                          int height = 960)
{
    const libvgcode::GCodeInputData path = make_zigzag_path();
    const size_t mid = path.vertices.size() / 2;
    const libvgcode::PathVertex& mid_v = path.vertices[mid];

    const libvgcode::Vec3 center = {
        mid_v.position[0],
        mid_v.position[1],
        extrusion_render_z(mid_v),
    };
    const libvgcode::Vec3 eye = {
        center[0] + 0.5f,
        center[1] - 2.2f,
        center[2] + 2.8f,
    };

    RenderOptions opts;
    opts.width              = width;
    opts.height             = height;
    opts.px_per_mm          = 500.f;
    // Force a chunk boundary at every bend.
    opts.max_chunk_vertices = 4;
    opts.cross_section      = libvgcode::EExtrusionCrossSection::Squeeze;
    render_preview_png(output_path, path, eye, center, opts);
}

// One long G1, framed close enough to expose the structural weld-puck union
// without the micro-grain normal map competing with it.
inline void render_weld_bead_closeup_preview(const std::filesystem::path& output_path,
                                             int width = 1280,
                                             int height = 960)
{
    libvgcode::GCodeInputData path;
    path.vertices = {
        extrude_vertex({ -8.f, 0.f, 0.f }),
        extrude_vertex({  8.f, 0.f, 0.f }),
    };
    RenderOptions opts;
    opts.width = width;
    opts.height = height;
    opts.px_per_mm = 600.f;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    opts.surface_grain = false;
    const libvgcode::Vec3 center = { 0.f, 0.f, 0.05f };
    const libvgcode::Vec3 eye = { 0.7f, -1.45f, 1.15f };
    render_preview_png(output_path, path, eye, center, opts);
}

// Top-surface infill patch: parallel beads at bead-width spacing, each its own
// polyline (Travel hop between lines, as GCodeProcessor emits).
inline libvgcode::GCodeInputData make_infill_field_path(int lines = 40,
                                                        float line_length = 30.f,
                                                        int edges_per_line = 10,
                                                        float spacing = 0.45f)
{
    libvgcode::GCodeInputData data;
    data.vertices.reserve(static_cast<size_t>(lines) * (edges_per_line + 2));
    for (int l = 0; l < lines; ++l) {
        const float y  = static_cast<float>(l) * spacing;
        const float x0 = (l % 2 == 0) ? -0.5f * line_length : 0.5f * line_length;
        const float dx = (l % 2 == 0) ? line_length : -line_length;
        libvgcode::PathVertex hop = extrude_vertex({ x0, y, 0.f });
        hop.type = libvgcode::EMoveType::Travel;
        data.vertices.push_back(hop);
        for (int e = 1; e <= edges_per_line; ++e)
            data.vertices.push_back(extrude_vertex({
                x0 + dx * static_cast<float>(e) / static_cast<float>(edges_per_line),
                y,
                0.f,
            }));
    }
    return data;
}

// App-faithful grazing view: orthographic camera (preview default) sighting
// along a top-infill field at a shallow angle, app-default 16 ray steps.
// The old shader loses most of the field ("missing mass").
inline void render_field_grazing_preview(const std::filesystem::path& output_path,
                                         int width = 1280,
                                         int height = 960)
{
    const libvgcode::GCodeInputData path = make_infill_field_path();
    const float mid_y = 0.45f * 0.5f * 39.f;

    const libvgcode::Vec3 center = { 0.f, mid_y, -0.1f };
    const libvgcode::Vec3 eye    = { 25.f, mid_y, 1.2f }; // ~3° above the surface

    RenderOptions opts;
    opts.width          = width;
    opts.height         = height;
    opts.raymarch_steps = 16;
    opts.ortho          = true;
    opts.ortho_half_h   = 4.f;
    render_preview_png(output_path, path, eye, center, opts);
}

// Far ortho view of the field where beads are ~2 px: renders LOD off vs. on
// (threshold 3 px, as a user might set) and reports the coverage/brightness
// ratio. Pre-fix, LOD looked darker and thinner; ratios should now be ~1.
inline void render_field_lod_report(const std::filesystem::path& out_full,
                                    const std::filesystem::path& out_lod,
                                    int width = 1280,
                                    int height = 960)
{
    const libvgcode::GCodeInputData path = make_infill_field_path();
    const float mid_y = 0.45f * 0.5f * 39.f;

    const libvgcode::Vec3 center = { 0.f, mid_y, 0.f };
    const libvgcode::Vec3 eye    = { 60.f, mid_y - 40.f, 50.f };

    RenderOptions opts;
    opts.width          = width;
    opts.height         = height;
    opts.raymarch_steps = 16;
    opts.ortho          = true;
    opts.ortho_half_h   = 110.f; // px_per_mm ≈ 4.4 → 0.45 mm bead ≈ 2 px

    const std::vector<uint8_t> full = render_preview_rgba(path, eye, center, opts);
    opts.lod_min_bead_px = 3.f;
    const std::vector<uint8_t> lod = render_preview_rgba(path, eye, center, opts);

    if (!write_png_rgba(out_full, opts.width, opts.height, full))
        throw std::runtime_error("failed to write png: " + out_full.string());
    if (!write_png_rgba(out_lod, opts.width, opts.height, lod))
        throw std::runtime_error("failed to write png: " + out_lod.string());

    double full_cov = 0.0;
    double lod_cov  = 0.0;
    const double full_lum = mean_lit_luminance(full, full_cov);
    const double lod_lum  = mean_lit_luminance(lod, lod_cov);
    std::printf("LOD report: coverage %.4f -> %.4f (ratio %.3f), lit luminance %.1f -> %.1f (ratio %.3f)\n",
                full_cov, lod_cov, full_cov > 0.0 ? lod_cov / full_cov : 0.0,
                full_lum, lod_lum, full_lum > 0.0 ? lod_lum / full_lum : 0.0);
}

// Solid rectilinear block: serpentine infill per layer with g-code style
// boundary duplicates, alternating direction per layer. Dense enough that a
// close-up camera has many beads stacked behind every pixel — the worst-case
// overdraw scene for the raymarch fragment shader.
inline libvgcode::GCodeInputData make_dense_block_path(int layers = 40,
                                                       float size_mm = 40.f,
                                                       float spacing = 0.45f,
                                                       float layer_h = 0.2f,
                                                       int segments_per_line = 1)
{
    libvgcode::GCodeInputData data;
    const int lines = static_cast<int>(size_mm / spacing);
    data.vertices.reserve(static_cast<size_t>(layers) * lines * (segments_per_line + 2));
    for (int l = 0; l < layers; ++l) {
        const float z = layer_h * static_cast<float>(l + 1);
        const bool along_x = (l % 2 == 0);
        for (int i = 0; i < lines; ++i) {
            const float c = -0.5f * size_mm + spacing * static_cast<float>(i);
            const bool fwd = (i % 2 == 0);
            const float a = fwd ? -0.5f * size_mm : 0.5f * size_mm;
            const float b = -a;
            libvgcode::Vec3 p0 = along_x ? libvgcode::Vec3{ a, c, z } : libvgcode::Vec3{ c, a, z };
            // Boundary duplicate before each line, as GCodeProcessor emits.
            data.vertices.push_back(extrude_vertex(p0, layer_h, spacing));
            data.vertices.push_back(extrude_vertex(p0, layer_h, spacing));
            // Subdivide the straight line into many nearly-collinear G1 moves,
            // as a real slicer's infill/Arachne output does — a single visual
            // "line" is usually dozens of short segments, not one long edge.
            for (int s = 1; s <= segments_per_line; ++s) {
                const float t = static_cast<float>(s) / static_cast<float>(segments_per_line);
                const float x = along_x ? (a + (b - a) * t) : c;
                const float y = along_x ? c : (a + (b - a) * t);
                data.vertices.push_back(extrude_vertex({ x, y, z }, layer_h, spacing));
            }
        }
    }
    return data;
}

// Median GPU frame time for a scene/camera, app-default settings. Renders
// warmup + timed frames with glFinish around each so the reading is the real
// per-frame GPU+driver cost, not queue depth.
struct FrameBenchmarkBreakdown {
    double wall_ms{ 0.0 };
    double clear_submit_ms{ 0.0 };
    double cpu_submit_ms{ 0.0 };
    double gpu_wait_ms{ 0.0 };
    double segment_setup_ms{ 0.0 };
    double nearest_bucket_ms{ 0.0 };
    double guarded_buckets_ms{ 0.0 };
    double depth_snapshot_ms{ 0.0 };
    double inner_core_depth_ms{ 0.0 };
    double options_ms{ 0.0 };
    size_t bucket_count{ 0 };
    std::vector<libvgcode::FrameRenderBucketProfile> buckets;
};

inline double benchmark_scene_ms(const libvgcode::GCodeInputData& path_data,
                                 libvgcode::Vec3 eye,
                                 libvgcode::Vec3 center,
                                 const RenderOptions& opts,
                                 const std::filesystem::path& out_png = {},
                                 FrameBenchmarkBreakdown* breakdown = nullptr,
                                 size_t visible_layer_count = 0,
                                 int fragment_profile_mode = 0,
                                 FrameBenchmarkBreakdown* sampled_frame = nullptr,
                                 bool collect_frame_profile = false)
{
    const int width  = opts.width;
    const int height = opts.height;

    GlContext ctx(width, height);
    compile_libvgcode_shaders();

    libvgcode::Viewer viewer;
    const char* version = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    viewer.init(version ? version : "3.2");
    viewer.set_frame_profiling_enabled(collect_frame_profile);
    viewer.set_fragment_profile_mode(fragment_profile_mode);

    libvgcode::ExtrusionRenderSettings er;
    er.raymarch_steps     = opts.raymarch_steps;
    er.max_chunk_vertices = opts.max_chunk_vertices;
    er.tight_proxy        = opts.tight_proxy;
    er.individual_edge_sdf = opts.individual_edge_sdf;
    er.skinny_chunk_sdf   = opts.skinny_chunk_sdf;
    er.inner_core_depth_guard = opts.inner_core_depth_guard;
    er.cross_section      = opts.cross_section;
    er.overlap            = opts.overlap;
    er.lod_min_bead_px    = opts.lod_min_bead_px;
    viewer.set_extrusion_render_settings(er);
    if (viewer.get_extrusion_render_settings().inner_core_depth_guard != opts.inner_core_depth_guard)
        throw std::runtime_error("inner-core depth guard setting was not retained by Viewer");
    if (viewer.get_extrusion_render_settings().overlap != opts.overlap)
        throw std::runtime_error("overlap setting was not retained by Viewer");
    viewer.set_screen_px_per_mm(opts.px_per_mm);

    libvgcode::GCodeInputData data = path_data;
    viewer.load(std::move(data));
    if (visible_layer_count != 0) {
        const size_t layers = viewer.get_layers_count();
        viewer.set_layers_view_range(0, static_cast<libvgcode::Interval::value_type>(
            std::min(visible_layer_count, layers) - 1));
    }

    GLuint fbo = 0, color_tex = 0, depth_rb = 0;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glGenTextures(1, &color_tex);
    glBindTexture(GL_TEXTURE_2D, color_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_tex, 0);
    glGenRenderbuffers(1, &depth_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_rb);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        throw std::runtime_error("FBO incomplete");

    glViewport(0, 0, width, height);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.18f, 0.18f, 0.20f, 1.f);

    const libvgcode::Mat4x4 view = look_at(eye, center, { 0.f, 0.f, 1.f });
    const libvgcode::Vec3 ext = bbox_extent(viewer.get_extrusion_bounding_box());
    const float span = std::max({ ext[0], ext[1], ext[2], 1.f });
    const float aspect = static_cast<float>(width) / height;
    const libvgcode::Mat4x4 proj = opts.ortho
        ? orthographic(opts.ortho_half_h * aspect, opts.ortho_half_h, 0.05f, span * 20.f)
        : perspective(libvgcode::PI * 0.12f, aspect, 0.05f, span * 20.f);

    const int warmup = 3;
    const int timed  = 15;
    std::vector<double> wall_ms;
    std::vector<double> clear_submit_ms;
    std::vector<double> cpu_submit_ms;
    std::vector<double> gpu_wait_ms;
    std::vector<double> segment_setup_ms;
    std::vector<double> nearest_bucket_ms;
    std::vector<double> guarded_buckets_ms;
    std::vector<double> depth_snapshot_ms;
    std::vector<double> inner_core_depth_ms;
    std::vector<double> options_ms;
    wall_ms.reserve(timed);
    clear_submit_ms.reserve(timed);
    cpu_submit_ms.reserve(timed);
    gpu_wait_ms.reserve(timed);
    segment_setup_ms.reserve(timed);
    nearest_bucket_ms.reserve(timed);
    guarded_buckets_ms.reserve(timed);
    depth_snapshot_ms.reserve(timed);
    inner_core_depth_ms.reserve(timed);
    options_ms.reserve(timed);
    size_t bucket_count = 0;

    for (int f = 0; f < warmup + timed; ++f) {
        // Drain the preceding frame before starting this sample. This prevents
        // CPU command submission from borrowing time from another frame.
        glFinish();
        const auto frame_begin = std::chrono::steady_clock::now();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        const auto clear_end = std::chrono::steady_clock::now();
        const auto submit_begin = std::chrono::steady_clock::now();
        viewer.render(view, proj);
        const auto submit_end = std::chrono::steady_clock::now();
        const libvgcode::FrameRenderProfile profile = viewer.get_last_frame_profile();
        bucket_count = profile.bucket_count;
        glFinish();
        const auto frame_end = std::chrono::steady_clock::now();

        if (f >= warmup) {
            const double submit = std::chrono::duration<double, std::milli>(submit_end - submit_begin).count();
            const double wall = std::chrono::duration<double, std::milli>(frame_end - frame_begin).count();
            wall_ms.push_back(wall);
            clear_submit_ms.push_back(std::chrono::duration<double, std::milli>(clear_end - frame_begin).count());
            cpu_submit_ms.push_back(submit);
            gpu_wait_ms.push_back(std::chrono::duration<double, std::milli>(frame_end - submit_end).count());
            segment_setup_ms.push_back(profile.segment_setup_ms);
            nearest_bucket_ms.push_back(profile.nearest_bucket_ms);
            guarded_buckets_ms.push_back(profile.guarded_buckets_ms);
            depth_snapshot_ms.push_back(profile.depth_snapshot_ms);
            inner_core_depth_ms.push_back(profile.inner_core_depth_ms);
            options_ms.push_back(profile.options_ms);
            // Capture a settled individual frame from the middle of the
            // sample window; the separate `breakdown` output remains a median.
            if (sampled_frame != nullptr && f == warmup + timed / 2) {
                sampled_frame->wall_ms = wall;
                sampled_frame->clear_submit_ms = std::chrono::duration<double, std::milli>(clear_end - frame_begin).count();
                sampled_frame->cpu_submit_ms = submit;
                sampled_frame->gpu_wait_ms = std::chrono::duration<double, std::milli>(frame_end - submit_end).count();
                sampled_frame->segment_setup_ms = profile.segment_setup_ms;
                sampled_frame->nearest_bucket_ms = profile.nearest_bucket_ms;
                sampled_frame->guarded_buckets_ms = profile.guarded_buckets_ms;
                sampled_frame->depth_snapshot_ms = profile.depth_snapshot_ms;
                sampled_frame->inner_core_depth_ms = profile.inner_core_depth_ms;
                sampled_frame->options_ms = profile.options_ms;
                sampled_frame->bucket_count = profile.bucket_count;
                sampled_frame->buckets = profile.buckets;
            }
        }
    }

    auto median = [](std::vector<double>& samples) {
        std::sort(samples.begin(), samples.end());
        return samples[samples.size() / 2];
    };
    const double median_wall = median(wall_ms);
    if (breakdown != nullptr) {
        breakdown->wall_ms        = median_wall;
        breakdown->clear_submit_ms = median(clear_submit_ms);
        breakdown->cpu_submit_ms  = median(cpu_submit_ms);
        breakdown->gpu_wait_ms    = median(gpu_wait_ms);
        breakdown->segment_setup_ms = median(segment_setup_ms);
        breakdown->nearest_bucket_ms = median(nearest_bucket_ms);
        breakdown->guarded_buckets_ms = median(guarded_buckets_ms);
        breakdown->depth_snapshot_ms = median(depth_snapshot_ms);
        breakdown->inner_core_depth_ms = median(inner_core_depth_ms);
        breakdown->options_ms = median(options_ms);
        breakdown->bucket_count = bucket_count;
    }

    if (!out_png.empty()) {
        std::vector<uint8_t> pixels(static_cast<size_t>(width) * height * 4);
        glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        write_png_rgba(out_png, width, height, pixels);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteRenderbuffers(1, &depth_rb);
    glDeleteTextures(1, &color_tex);
    glDeleteFramebuffers(1, &fbo);
    viewer.shutdown();
    return median_wall;
}

struct CollinearRenderCoalescingResult
{
    ImageDifference image_difference;
    size_t tight_proxy_instances{ 0 };
};

// A run split into many G1 moves must draw exactly like its single-edge
// equivalent, while the desktop tight-proxy path gets one render edge rather
// than one proxy per source G1. This deliberately uses max_chunk_vertices=1:
// the render-only coalesced edge is still a legal one-edge chunk.
inline CollinearRenderCoalescingResult verify_collinear_render_coalescing()
{
    const libvgcode::GCodeInputData split = make_long_straight_path(30, 30.f);
    libvgcode::GCodeInputData single;
    single.vertices = {
        extrude_vertex({ -15.f, 0.f, 0.f }),
        extrude_vertex({  15.f, 0.f, 0.f }),
    };

    const libvgcode::Vec3 center = { 0.f, 0.f, -0.1f };
    const libvgcode::Vec3 eye = { 10.f, -14.f, 8.f };
    RenderOptions opts;
    opts.width = 768;
    opts.height = 576;
    opts.max_chunk_vertices = 1;
    opts.tight_proxy = true;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;

    CollinearRenderCoalescingResult result;
    result.image_difference = compare_rgba(render_preview_rgba(single, eye, center, opts),
                                           render_preview_rgba(split, eye, center, opts));

    FrameBenchmarkBreakdown sampled_frame;
    benchmark_scene_ms(split, eye, center, opts, {}, nullptr, 0, 0, &sampled_frame, true);
    for (const libvgcode::FrameRenderBucketProfile& bucket : sampled_frame.buckets)
        result.tight_proxy_instances += bucket.instance_count;
    return result;
}

// Straight-down close zoom, real desktop resolution, many-layer part —
// matches the "any area where lines cover most of the screen" repro rather
// than --bench's smaller/simpler scene. Frame time scales ~linearly with
// `layers` here (verified 40/100/200/400 all land within noise of the ratio
// of layer counts) because every stacked layer pays full raymarch cost
// regardless of whether it ends up occluded — there is currently no
// occlusion culling for this shader (see NOTES.md "Performance"). Vary
// `spacing` (denser infill) or `raymarch_steps` to probe other hypotheses;
// spacing barely matters (2.25x more lines/layer -> ~15% more time) and
// raymarch_steps barely matters (5x steps -> ~5% more time) — the prepass
// that runs once per fragment regardless of hit/miss/step-count dominates.
inline void run_profile_extreme(int layers = 150, float spacing = 0.45f, int raymarch_steps = 16,
                                bool inner_core_depth_guard = true)
{
    const libvgcode::GCodeInputData path = make_dense_block_path(layers, 40.f, spacing, 0.2f, 24);
    const float top_z = 0.2f * static_cast<float>(layers);

    RenderOptions opts;
    opts.width          = 1920;
    opts.height         = 1080;
    opts.raymarch_steps = raymarch_steps;
    opts.inner_core_depth_guard = inner_core_depth_guard;
    opts.ortho          = true;
    opts.cross_section  = libvgcode::EExtrusionCrossSection::Squeeze;
    opts.ortho_half_h   = 1.5f; // ~3mm across the frame height

    // Straight down: worst case for overdraw (all 40 layers stack behind
    // every pixel with no horizontal separation, unlike an oblique angle).
    const libvgcode::Vec3 center = { 0.f, 0.f, top_z };
    const libvgcode::Vec3 eye    = { 0.f, 0.001f, top_z + 30.f };
    const double ms = benchmark_scene_ms(path, eye, center, opts, "extrusion_preview_profile_extreme.png");
    std::printf("PROFILE extreme close+top-down 1920x1080 layers=%d spacing=%.2f steps=%d inner-core=%s: %.2f ms/frame (%.2f fps)\n",
                layers, spacing, raymarch_steps, inner_core_depth_guard ? "on" : "off",
                ms, ms > 0.0 ? 1000.0 / ms : 0.0);
}

// Benchmark a real g-code file: whole-part view plus a close zoom onto the
// bbox center at ~mid-height, real desktop resolution — the same "lines
// cover most of the screen" scenario as run_profile_extreme, but on actual
// sliced geometry instead of a synthetic block.
inline void run_gcode_benchmark(const std::filesystem::path& gcode_path, float close_half_h = 3.f,
                                float offset_x = 0.f, float offset_y = 0.f, bool layer_scaling = false,
                                int fragment_profile_mode = 0, int max_chunk_vertices = 8, bool tight_proxy = false,
                                bool inner_core_depth_guard = true, bool individual_edge_sdf = false,
                                bool skinny_chunk_sdf = false)
{
    const libvgcode::GCodeInputData path = load_gcode_paths(gcode_path);
    const GCodeSceneBounds scene = get_gcode_scene_bounds(path);
    std::printf("gcode bench scene: %zu vertices (%zu extrude), bbox diag %.2f mm\n",
                path.vertices.size(), scene.extrusion_vertex_count, scene.diagonal);

    RenderOptions opts;
    opts.width          = 1920;
    opts.height         = 1080;
    opts.raymarch_steps = 16;
    opts.max_chunk_vertices = max_chunk_vertices;
    opts.tight_proxy = tight_proxy;
    opts.inner_core_depth_guard = inner_core_depth_guard;
    opts.individual_edge_sdf = individual_edge_sdf;
    opts.skinny_chunk_sdf = skinny_chunk_sdf;
    opts.cross_section  = libvgcode::EExtrusionCrossSection::Squeeze;

    // Official real-G-code benchmark view: a 2x zoomed oblique whole-part
    // view (45-degree rear, 20-degree image-X tilt, 20-degree yaw). It fills
    // the viewport with real multi-layer geometry while retaining silhouettes
    // and occlusion patterns that a bed-wide view hides.
    constexpr float deg_to_rad = libvgcode::PI / 180.0f;
    constexpr float yaw         = 65.0f * deg_to_rad; // 45-degree rear + 20-degree yaw
    constexpr float elevation   = 65.0f * deg_to_rad; // 45-degree rear + 20-degree image-X tilt
    constexpr float camera_distance = 1.5f;
    const float horizontal      = camera_distance * scene.diagonal * std::cos(elevation);
    const libvgcode::Vec3 whole_eye = {
        scene.center[0] + horizontal * std::cos(yaw),
        scene.center[1] - horizontal * std::sin(yaw),
        scene.center[2] + camera_distance * scene.diagonal * std::sin(elevation),
    };
    {
        opts.ortho = false;
        opts.px_per_mm = static_cast<float>(opts.height) / scene.diagonal;
        const double ms = benchmark_scene_ms(path, whole_eye, scene.center, opts, "extrusion_preview_gcode_bench_whole.png",
                                             nullptr, 0, fragment_profile_mode);
        const char* mode = individual_edge_sdf ? " individual-edge" : (skinny_chunk_sdf ? " skinny-chunk" : "");
        std::printf("gcode bench%s: whole part %.2f ms/frame (%.1f fps)\n", mode,
                    ms, ms > 0.0 ? 1000.0 / ms : 0.0);
    }

    // Close zoom on the bbox center, straight down from above — worst case
    // for overdraw, matching how a user actually zooms in on a dense area.
    const libvgcode::Vec3 close_center = { scene.center[0] + offset_x, scene.center[1] + offset_y, scene.center[2] };
    const libvgcode::Vec3 close_eye    = { close_center[0], close_center[1] + 0.001f, close_center[2] + 0.5f * scene.diagonal };
    {
        opts.ortho = true;
        opts.ortho_half_h = close_half_h;
        const double ms = benchmark_scene_ms(path, close_eye, close_center, opts, "extrusion_preview_gcode_bench_close.png",
                                             nullptr, 0, fragment_profile_mode);
        const char* mode = individual_edge_sdf ? " individual-edge" : (skinny_chunk_sdf ? " skinny-chunk" : "");
        std::printf("gcode bench%s: close zoom (half_h=%.1fmm) %.2f ms/frame (%.1f fps)\n", mode, close_half_h,
                    ms, ms > 0.0 ? 1000.0 / ms : 0.0);
    }

    if (layer_scaling) {
        const size_t total_layers = scene.layer_count;

        std::vector<size_t> layer_counts = { 1, 10 };
        for (size_t percent = 10; percent <= 100; percent += 10)
            layer_counts.push_back(std::max<size_t>(1, (total_layers * percent + 99) / 100));
        std::sort(layer_counts.begin(), layer_counts.end());
        layer_counts.erase(std::unique(layer_counts.begin(), layer_counts.end()), layer_counts.end());

        std::printf("gcode bench layer scaling: %zu total layers; visible bottom layers -> whole/close ms\n", total_layers);
        for (const size_t layers : layer_counts) {
            opts.ortho = false;
            opts.px_per_mm = static_cast<float>(opts.height) / scene.diagonal;
            const double whole_ms = benchmark_scene_ms(path, whole_eye, scene.center, opts, {}, nullptr, layers, fragment_profile_mode);

            opts.ortho = true;
            opts.ortho_half_h = close_half_h;
            const double close_ms = benchmark_scene_ms(path, close_eye, close_center, opts, {}, nullptr, layers, fragment_profile_mode);
            std::printf("  %4zu (%3zu%%): %7.2f / %7.2f ms\n", layers,
                        (layers * 100 + total_layers / 2) / total_layers, whole_ms, close_ms);
        }
    }
}

// Detailed one-frame report for the production whole-Benchy camera. The
// aggregate profiler numbers above are useful for trends; this exposes compact
// contiguous depth-bucket groups without making the profiler itself dominate
// the frame.
inline void run_gcode_frame_breakdown(const std::filesystem::path& gcode_path, int max_chunk_vertices = 8,
                                      bool tight_proxy = true, bool inner_core_depth_guard = true)
{
    const libvgcode::GCodeInputData path = load_gcode_paths(gcode_path);
    const GCodeSceneBounds scene = get_gcode_scene_bounds(path);

    RenderOptions opts;
    opts.width = 1920;
    opts.height = 1080;
    opts.raymarch_steps = 16;
    opts.max_chunk_vertices = max_chunk_vertices;
    opts.tight_proxy = tight_proxy;
    opts.inner_core_depth_guard = inner_core_depth_guard;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    opts.ortho = false;
    opts.px_per_mm = static_cast<float>(opts.height) / scene.diagonal;

    constexpr float deg_to_rad = libvgcode::PI / 180.0f;
    constexpr float yaw = 65.0f * deg_to_rad;
    constexpr float elevation = 65.0f * deg_to_rad;
    constexpr float camera_distance = 1.5f;
    const float horizontal = camera_distance * scene.diagonal * std::cos(elevation);
    const libvgcode::Vec3 eye = {
        scene.center[0] + horizontal * std::cos(yaw),
        scene.center[1] - horizontal * std::sin(yaw),
        scene.center[2] + camera_distance * scene.diagonal * std::sin(elevation),
    };

    FrameBenchmarkBreakdown frame;
    benchmark_scene_ms(path, eye, scene.center, opts, {}, nullptr, 0, 0, &frame, true);

    const double limit = 0.20 * frame.wall_ms;
    double accounted = frame.clear_submit_ms + frame.segment_setup_ms + frame.inner_core_depth_ms + frame.options_ms;
    double largest = std::max({ frame.clear_submit_ms, frame.segment_setup_ms, frame.inner_core_depth_ms, frame.options_ms });
    std::printf("gcode frame breakdown: %.2f ms; 20%% limit %.2f ms; %zu depth buckets in %zu timed groups\n",
                frame.wall_ms, limit, frame.bucket_count, frame.buckets.size());
    std::printf("  clear %.3f ms, segment setup submit %.3f ms, inner core %.3f ms, options %.3f ms\n",
                frame.clear_submit_ms, frame.segment_setup_ms, frame.inner_core_depth_ms, frame.options_ms);
    for (const libvgcode::FrameRenderBucketProfile& bucket : frame.buckets) {
        accounted += bucket.render_ms;
        largest = std::max(largest, bucket.render_ms);
        std::printf("  buckets %02zu-%02zu: %6zu instances, snapshots + SDF %.3f ms (%.1f%%)\n",
                    bucket.first_bucket, bucket.last_bucket - 1, bucket.instance_count, bucket.render_ms,
                    frame.wall_ms > 0.0 ? 100.0 * bucket.render_ms / frame.wall_ms : 0.0);
    }
    const double unaccounted = std::max(0.0, frame.wall_ms - accounted);
    largest = std::max(largest, unaccounted);
    std::printf("  remaining frame overhead %.3f ms; largest individual unit %.3f ms (%.1f%%)\n",
                unaccounted, largest, frame.wall_ms > 0.0 ? 100.0 * largest / frame.wall_ms : 0.0);
}

// Production acceptance set for the bundled 3DBenchy. The scenes intentionally
// use the libvgcode defaults instead of fixture-only lighting, so their
// extrusion material and tight-proxy path match the application's preview.
// They cover the user-visible layer slider states as well as distinct camera
// directions: one top layer, a close oblique slice, a side-on stack, and the
// complete isometric model.
inline void render_benchy_scene_set(const std::filesystem::path& gcode_path,
                                    const std::filesystem::path& output_dir,
                                    bool individual_edge_sdf = false,
                                    bool skinny_chunk_sdf = true)
{
    const libvgcode::GCodeInputData path = load_gcode_paths(gcode_path);
    const GCodeSceneBounds scene = get_gcode_scene_bounds(path);
    if (scene.layer_count == 0)
        throw std::runtime_error("Benchy scene has no layers");

    std::filesystem::create_directories(output_dir);
    RenderOptions opts;
    opts.width = 1920;
    opts.height = 1080;
    opts.individual_edge_sdf = individual_edge_sdf;
    opts.skinny_chunk_sdf = skinny_chunk_sdf && !individual_edge_sdf;
    opts.ssao_enabled = true;
    opts.ssao_intensity = 0.65f;
    opts.ssao_radius_mm = 1.50f;
    opts.ssao_bias_mm = 0.05f;
    opts.ssao_max_depth_mm = 2.00f;

    const libvgcode::Vec3 top_center = { scene.center[0], scene.center[1], scene.max[2] };
    const libvgcode::Vec3 top_eye = { top_center[0], top_center[1] + 0.001f, top_center[2] + 0.5f * scene.diagonal };

    opts.ortho = true;
    opts.ortho_half_h = 3.f;
    opts.visible_layer_first = scene.layer_count - 1;
    opts.visible_layer_count = 1;
    render_preview_png(output_dir / "benchy_top_001_layer.png", path, top_eye, top_center, opts);

    const size_t close_layers = std::min<size_t>(24, scene.layer_count);
    opts.ortho_half_h = 8.f;
    opts.visible_layer_first = scene.layer_count - close_layers;
    opts.visible_layer_count = close_layers;
    const libvgcode::Vec3 close_eye = { top_center[0] + 12.f, top_center[1] - 14.f, top_center[2] + 15.f };
    render_preview_png(output_dir / "benchy_oblique_024_layers.png", path, close_eye, top_center, opts);

    const size_t side_layers = std::min<size_t>(96, scene.layer_count);
    opts.ortho_half_h = 18.f;
    opts.visible_layer_first = scene.layer_count - side_layers;
    opts.visible_layer_count = side_layers;
    const libvgcode::Vec3 side_center = { top_center[0], top_center[1], top_center[2] - 8.f };
    const libvgcode::Vec3 side_eye = { side_center[0] - 4.f, side_center[1] - 32.f, side_center[2] + 9.f };
    render_preview_png(output_dir / "benchy_side_096_layers.png", path, side_eye, side_center, opts);

    constexpr float deg_to_rad = libvgcode::PI / 180.0f;
    constexpr float yaw = 65.0f * deg_to_rad;       // 45-degree rear + 20-degree yaw
    constexpr float elevation = 65.0f * deg_to_rad; // 45-degree rear + 20-degree image-X tilt
    constexpr float camera_distance = 1.5f;
    const float horizontal = camera_distance * scene.diagonal * std::cos(elevation);
    const libvgcode::Vec3 whole_eye = {
        scene.center[0] + horizontal * std::cos(yaw),
        scene.center[1] - horizontal * std::sin(yaw),
        scene.center[2] + camera_distance * scene.diagonal * std::sin(elevation),
    };
    opts.ortho = false;
    // Perspective SSAO needs the camera near-plane pixel scale. A whole-model
    // px/mm value collapses the depth-aware radius to one pixel at this view.
    opts.px_per_mm = perspective_near_px_per_mm(libvgcode::PI * 0.12f,
                                                 static_cast<float>(opts.width) / opts.height,
                                                 0.05f, opts.width);
    opts.visible_layer_first = 0;
    opts.visible_layer_count = 0;
    render_preview_png(output_dir / "benchy_isometric_all_layers.png", path, whole_eye, scene.center, opts);

    const char* mode_name = individual_edge_sdf ? "individual-edge SDF" :
        (skinny_chunk_sdf ? "skinny-chunk SDF" : "parent-chunk SDF");
    std::printf("Wrote %s Benchy scene set to %s (1, %zu, %zu, and all %zu layers)\n", mode_name,
                output_dir.string().c_str(), close_layers, side_layers, scene.layer_count);
}

inline void render_benchy_top_reflection(const std::filesystem::path& gcode_path,
                                         const std::filesystem::path& output_path)
{
    const libvgcode::GCodeInputData path = load_gcode_paths(gcode_path);
    const GCodeSceneBounds scene = get_gcode_scene_bounds(path);

    constexpr float deg_to_rad = libvgcode::PI / 180.0f;
    constexpr float yaw = 55.0f * deg_to_rad;
    constexpr float elevation = 45.0f * deg_to_rad;
    const float distance = 1.55f * scene.diagonal;
    const float horizontal = distance * std::cos(elevation);
    const libvgcode::Vec3 eye = {
        scene.center[0] + horizontal * std::cos(yaw),
        scene.center[1] - horizontal * std::sin(yaw),
        scene.center[2] + distance * std::sin(elevation),
    };

    RenderOptions opts;
    opts.width = 1280;
    opts.height = 900;
    opts.screen_space_reflection = true;
    opts.screen_space_reflection_strength = 0.72f;
    opts.screen_space_reflection_max_distance_mm = 10.0f;
    opts.screen_space_reflection_top_normal_min = 0.72f;
    opts.screen_space_reflection_min_height_mm = 0.12f;
    opts.ssao_enabled = true;
    render_preview_png(output_path, path, eye, scene.center, opts);
}

inline void run_gcode_chunk_scaling(const std::filesystem::path& gcode_path)
{
    const libvgcode::GCodeInputData path = load_gcode_paths(gcode_path);
    libvgcode::Vec3 bb_min = { 1e9f, 1e9f, 1e9f };
    libvgcode::Vec3 bb_max = { -1e9f, -1e9f, -1e9f };
    std::vector<float> xs;
    std::vector<float> ys;
    for (const libvgcode::PathVertex& v : path.vertices) {
        if (v.type != libvgcode::EMoveType::Extrude)
            continue;
        xs.push_back(v.position[0]);
        ys.push_back(v.position[1]);
        for (int i = 0; i < 3; ++i) {
            bb_min[i] = std::min(bb_min[i], v.position[i]);
            bb_max[i] = std::max(bb_max[i], v.position[i]);
        }
    }
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());
    const size_t trim = xs.size() / 100;
    bb_min[0] = xs[trim];
    bb_max[0] = xs[xs.size() - 1 - trim];
    bb_min[1] = ys[trim];
    bb_max[1] = ys[ys.size() - 1 - trim];
    const libvgcode::Vec3 center = { 0.5f * (bb_min[0] + bb_max[0]), 0.5f * (bb_min[1] + bb_max[1]), 0.5f * (bb_min[2] + bb_max[2]) };
    const float dx = bb_max[0] - bb_min[0];
    const float dy = bb_max[1] - bb_min[1];
    const float diag = std::max(std::sqrt(dx * dx + dy * dy), 1.f);
    constexpr float angle = 65.0f * libvgcode::PI / 180.0f;
    const float horizontal = 1.5f * diag * std::cos(angle);
    const libvgcode::Vec3 eye = { center[0] + horizontal * std::cos(angle), center[1] - horizontal * std::sin(angle), center[2] + 1.5f * diag * std::sin(angle) };

    RenderOptions opts;
    opts.width = 1920;
    opts.height = 1080;
    opts.raymarch_steps = 16;
    opts.cross_section = libvgcode::EExtrusionCrossSection::Squeeze;
    opts.px_per_mm = static_cast<float>(opts.height) / diag;
    for (const int vertices : { 1, 2, 4, 8, 12, 16, 24 }) {
        opts.max_chunk_vertices = vertices;
        const double ms = benchmark_scene_ms(path, eye, center, opts);
        std::printf("gcode bench chunk scaling: %2d vertices/chunk: %7.2f ms (%.1f fps)\n", vertices, ms, 1000.0 / ms);
    }
}

// Benchmark the two views the app is slow in: zoomed close onto the block's
// top surface (deep overdraw behind every pixel) and the whole bed in frame.
inline void run_render_benchmark()
{
    const libvgcode::GCodeInputData path = make_dense_block_path(40, 40.f, 0.45f, 0.2f, 24);
    const float top_z = 0.2f * 40.f;

    RenderOptions opts;
    opts.width          = 1280;
    opts.height         = 960;
    opts.raymarch_steps = 16;   // app default
    opts.ortho          = true; // app preview default
    opts.cross_section  = libvgcode::EExtrusionCrossSection::Squeeze;

    // Close-up: ~8 mm of the top surface fills the frame, viewed from ~35°
    // above — every pixel has dozens of buried layers behind it.
    const libvgcode::Vec3 close_center = { 0.f, 0.f, top_z };
    const libvgcode::Vec3 close_eye    = { 0.f, -30.f, top_z + 21.f };
    opts.ortho_half_h = 4.f;
    const double close_ms = benchmark_scene_ms(path, close_eye, close_center, opts, "extrusion_preview_bench_close.png");

    // Bed view: whole block small in frame.
    const libvgcode::Vec3 bed_center = { 0.f, 0.f, 0.5f * top_z };
    const libvgcode::Vec3 bed_eye    = { 60.f, -60.f, 60.f };
    opts.ortho_half_h = 60.f;
    const double bed_ms = benchmark_scene_ms(path, bed_eye, bed_center, opts, "extrusion_preview_bench_bed.png");

    std::printf("benchmark: close-up %.2f ms/frame (%.1f fps), bed view %.2f ms/frame (%.1f fps)\n",
                close_ms, close_ms > 0.0 ? 1000.0 / close_ms : 0.0,
                bed_ms, bed_ms > 0.0 ? 1000.0 / bed_ms : 0.0);
}

} // namespace extrusion_preview
