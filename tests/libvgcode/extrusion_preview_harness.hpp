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

inline void render_preview_png(const std::filesystem::path& output_path,
                               const libvgcode::GCodeInputData& path_data,
                               libvgcode::Vec3 eye,
                               libvgcode::Vec3 center,
                               int width = 1280,
                               int height = 960)
{
    GlContext ctx(width, height);
    compile_libvgcode_shaders();

    libvgcode::Viewer viewer;
    const char* version = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    viewer.init(version ? version : "3.2");

    libvgcode::ExtrusionRenderSettings er;
    er.raymarch_steps  = 32;
    er.height_scale    = 1.f;
    er.width_scale     = 1.f;
    er.cross_section   = libvgcode::EExtrusionCrossSection::Oval;
    er.shininess       = 48.f;
    er.ambient         = 0.22f;
    er.diffuse         = 0.72f;
    er.specular        = 0.4f;
    viewer.set_extrusion_render_settings(er);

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
    const libvgcode::Mat4x4 proj = perspective(libvgcode::PI * 0.12f, static_cast<float>(width) / height, 0.05f, span * 20.f);

    viewer.render(view, proj);
    glFinish();

    std::vector<uint8_t> pixels(static_cast<size_t>(width) * height * 4);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteRenderbuffers(1, &depth_rb);
    glDeleteTextures(1, &color_tex);
    glDeleteFramebuffers(1, &fbo);

    viewer.shutdown();

    if (!write_png_rgba(output_path, width, height, pixels))
        throw std::runtime_error("failed to write png: " + output_path.string());
}

inline void render_l_corner_preview(const std::filesystem::path& output_path,
                                   int width = 1280,
                                   int height = 960)
{
    const libvgcode::GCodeInputData path = make_l_corner_path();
    libvgcode::Vec3 eye;
    libvgcode::Vec3 center;
    frame_xy_corner(path.vertices[1], 1.f, 1.f, eye, center);
    render_preview_png(output_path, path, eye, center, width, height);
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

    render_preview_png(output_path, path, eye, center, width, height);
}

} // namespace extrusion_preview
