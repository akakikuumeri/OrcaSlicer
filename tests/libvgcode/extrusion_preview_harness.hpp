#pragma once

#define GLFW_INCLUDE_NONE
#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include "libvgcode/include/Viewer.hpp"
#include "libvgcode/include/GCodeInputData.hpp"
#include "libvgcode/src/Shaders.hpp"

#include <png.h>

#include <csetjmp>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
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
// the worst case for grazing-angle raymarch stalls.
inline libvgcode::GCodeInputData make_long_straight_path(int segments = 20, float length = 40.f)
{
    libvgcode::GCodeInputData data;
    data.vertices.reserve(static_cast<size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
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
    int   width           = 1280;
    int   height          = 960;
    int   raymarch_steps  = 32;   // app default is 16
    float lod_min_bead_px = 0.f;  // 0 = LOD off
    float px_per_mm       = 0.f;  // 0 = unset (ortho derives it automatically)
    bool  ortho           = false;
    float ortho_half_h    = 10.f; // world mm of half the viewport height (ortho only)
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
    er.raymarch_steps  = opts.raymarch_steps;
    er.height_scale    = 1.f;
    er.width_scale     = 1.f;
    er.cross_section   = libvgcode::EExtrusionCrossSection::Oval;
    er.shininess       = 48.f;
    er.ambient         = 0.22f;
    er.diffuse         = 0.72f;
    er.specular        = 0.4f;
    er.lod_min_bead_px = opts.lod_min_bead_px;
    viewer.set_extrusion_render_settings(er);
    // Ortho px_per_mm is exact — same convention as GCodeViewer (viewport px / near-plane width).
    float px_per_mm = opts.px_per_mm;
    if (px_per_mm <= 0.f && opts.ortho)
        px_per_mm = static_cast<float>(height) / (2.f * opts.ortho_half_h);
    viewer.set_screen_px_per_mm(px_per_mm);

    libvgcode::GCodeInputData data = path_data;
    viewer.load(std::move(data));

    GLuint fbo = 0;
    GLuint color_tex = 0;
    GLuint depth_rb = 0;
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
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const libvgcode::Mat4x4 view = look_at(eye, center, { 0.f, 0.f, 1.f });
    const libvgcode::Vec3 ext = bbox_extent(viewer.get_extrusion_bounding_box());
    const float span = std::max({ ext[0], ext[1], ext[2], 1.f });
    const float aspect = static_cast<float>(width) / height;
    const libvgcode::Mat4x4 proj = opts.ortho
        ? orthographic(opts.ortho_half_h * aspect, opts.ortho_half_h, 0.05f, span * 20.f)
        : perspective(libvgcode::PI * 0.12f, aspect, 0.05f, span * 20.f);

    viewer.render(view, proj);
    glFinish();

    std::vector<uint8_t> pixels(static_cast<size_t>(width) * height * 4);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteRenderbuffers(1, &depth_rb);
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
    libvgcode::GCodeInputData data;
    data.vertices.reserve(static_cast<size_t>(segments) + 1);
    const float a = half_angle_deg * libvgcode::PI / 180.f;
    float x = -0.5f * static_cast<float>(segments) * seg_len * std::cos(a);
    float y = 0.f;
    data.vertices.push_back(extrude_vertex({ x, y, 0.f }));
    for (int i = 0; i < segments; ++i) {
        const float dir = (i % 2 == 0) ? a : -a;
        x += seg_len * std::cos(dir);
        y += seg_len * std::sin(dir);
        data.vertices.push_back(extrude_vertex({ x, y, 0.f }));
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
    render_preview_png(output_path, path, eye, center, opts);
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
    opts.width      = width;
    opts.height     = height;
    opts.px_per_mm  = 500.f;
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

} // namespace extrusion_preview
