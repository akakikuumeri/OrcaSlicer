///|/ Copyright (c) Prusa Research 2023 Enrico Turri @enricoturri1966, Pavel Mikuš @Godrak, Vojtěch Bubník @bubnikv, Oleksandra Iushchenko @YuSanka
///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#include "ViewerImpl.hpp"
#include "../include/GCodeInputData.hpp"
#include "Shaders.hpp"
#include "ShadersES.hpp"
#include "OpenGLUtils.hpp"
#include "Utils.hpp"

#include <map>
#include <assert.h>
#include <stdexcept>
#include <cstdio>
#include <string>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace libvgcode {

struct ViewerLoadDiagnostics
{
    double reset_ms{ 0.0 };
    double scan_ms{ 0.0 };
    double extract_ms{ 0.0 };
    double coalesce_ms{ 0.0 };
    double gpu_init_ms{ 0.0 };
    double entities_collect_ms{ 0.0 };
    double entities_chunks_ms{ 0.0 };
    double entities_sort_ms{ 0.0 };
    double entities_proxies_ms{ 0.0 };
    double entities_upload_ms{ 0.0 };
    double entities_total_ms{ 0.0 };
    double colors_ms{ 0.0 };
    double total_ms{ 0.0 };
    size_t vertices{ 0 };
    size_t chunks{ 0 };
    size_t proxies{ 0 };
};

static thread_local ViewerLoadDiagnostics g_viewer_load_diagnostics;

static FILE* open_viewer_load_profile()
{
#if defined(_WIN32)
    const char* temp_dir = std::getenv("TEMP");
    if (temp_dir == nullptr)
        temp_dir = std::getenv("TMP");
    if (temp_dir == nullptr)
        return nullptr;
    char path[1024];
    std::snprintf(path, sizeof(path), "%s\\orca_viewer_load_profile.log", temp_dir);
    return std::fopen(path, "a");
#else
    return std::fopen("/tmp/orca_viewer_load_profile.log", "a");
#endif
}

#ifndef ENABLE_OPENGL_ES
// Chunks are split into draws of this size when the desktop depth guard is
// active. Chunks in a single draw do not benefit from ordering, so avoid the
// rebuild-time sort entirely for the common single-draw case.
// A dense 40 mm infill layer is typically about 2k chunks. Quarter-layer
// buckets reject buried geometry before it enters the expensive SDF march,
// while still amortizing the depth snapshot across dense infill.
static constexpr size_t DEPTH_GUARD_BUCKET_SIZE = 512;
#endif

template<class T, class O = T>
using IntegerOnly = std::enable_if_t<std::is_integral<T>::value, O>;

// Rounding up.
// 1.5 is rounded to 2
// 1.49 is rounded to 1
// 0.5 is rounded to 1,
// 0.49 is rounded to 0
// -0.5 is rounded to 0,
// -0.51 is rounded to -1,
// -1.5 is rounded to -1.
// -1.51 is rounded to -2.
// If input is not a valid float (it is infinity NaN or if it does not fit)
// the float to int conversion produces a max int on Intel and +-max int on ARM.
template<typename I>
inline IntegerOnly<I, I> fast_round_up(double a)
{
    // Why does Java Math.round(0.49999999999999994) return 1?
    // https://stackoverflow.com/questions/9902968/why-does-math-round0-49999999999999994-return-1
    return a == 0.49999999999999994 ? I(0) : I(floor(a + 0.5));
}

// Round to a bin with minimum two digits resolution.
// Equivalent to conversion to string with sprintf(buf, "%.2g", value) and conversion back to float, but faster.
static float round_to_bin(const float value)
{
//    assert(value >= 0);
    constexpr float const scale[5]     = { 100.f,  1000.f,  10000.f,  100000.f,  1000000.f };
    constexpr float const invscale[5]  = { 0.01f,  0.001f,  0.0001f,  0.00001f,  0.000001f };
    constexpr float const threshold[5] = { 0.095f, 0.0095f, 0.00095f, 0.000095f, 0.0000095f };
    // Scaling factor, pointer to the tables above.
    int                   i = 0;
    // While the scaling factor is not yet large enough to get two integer digits after scaling and rounding:
    for (; value < threshold[i] && i < 4; ++i);
    // At least on MSVC std::round() calls a complex function, which is pretty expensive.
    // our fast_round_up is much cheaper and it could be inlined.
//    return std::round(value * scale[i]) * invscale[i];
    double a = value * scale[i];
    assert(std::abs(a) < double(std::numeric_limits<int64_t>::max()));
    return fast_round_up<int64_t>(a) * invscale[i];
}

static Mat4x4 inverse(const Mat4x4& m)
{
    // ref: https://stackoverflow.com/questions/1148309/inverting-a-4x4-matrix

    Mat4x4 inv;

    inv[0] = m[5] * m[10] * m[15] -
             m[5] * m[11] * m[14] -
             m[9] * m[6] * m[15] +
             m[9] * m[7] * m[14] +
             m[13] * m[6] * m[11] -
             m[13] * m[7] * m[10];

    inv[4] = -m[4] * m[10] * m[15] +
             m[4] * m[11] * m[14] +
             m[8] * m[6] * m[15] -
             m[8] * m[7] * m[14] -
             m[12] * m[6] * m[11] +
             m[12] * m[7] * m[10];

    inv[8] = m[4] * m[9] * m[15] -
             m[4] * m[11] * m[13] -
             m[8] * m[5] * m[15] +
             m[8] * m[7] * m[13] +
             m[12] * m[5] * m[11] -
             m[12] * m[7] * m[9];

    inv[12] = -m[4] * m[9] * m[14] +
               m[4] * m[10] * m[13] +
               m[8] * m[5] * m[14] -
               m[8] * m[6] * m[13] -
               m[12] * m[5] * m[10] +
               m[12] * m[6] * m[9];

    inv[1] = -m[1] * m[10] * m[15] +
             m[1] * m[11] * m[14] +
             m[9] * m[2] * m[15] -
             m[9] * m[3] * m[14] -
             m[13] * m[2] * m[11] +
             m[13] * m[3] * m[10];

    inv[5] = m[0] * m[10] * m[15] -
             m[0] * m[11] * m[14] -
             m[8] * m[2] * m[15] +
             m[8] * m[3] * m[14] +
             m[12] * m[2] * m[11] -
             m[12] * m[3] * m[10];

    inv[9] = -m[0] * m[9] * m[15] +
             m[0] * m[11] * m[13] +
             m[8] * m[1] * m[15] -
             m[8] * m[3] * m[13] -
             m[12] * m[1] * m[11] +
             m[12] * m[3] * m[9];

    inv[13] = m[0] * m[9] * m[14] -
             m[0] * m[10] * m[13] -
             m[8] * m[1] * m[14] +
             m[8] * m[2] * m[13] +
             m[12] * m[1] * m[10] -
             m[12] * m[2] * m[9];

    inv[2] = m[1] * m[6] * m[15] -
             m[1] * m[7] * m[14] -
             m[5] * m[2] * m[15] +
             m[5] * m[3] * m[14] +
             m[13] * m[2] * m[7] -
             m[13] * m[3] * m[6];

    inv[6] = -m[0] * m[6] * m[15] +
             m[0] * m[7] * m[14] +
             m[4] * m[2] * m[15] -
             m[4] * m[3] * m[14] -
             m[12] * m[2] * m[7] +
             m[12] * m[3] * m[6];

    inv[10] = m[0] * m[5] * m[15] -
              m[0] * m[7] * m[13] -
              m[4] * m[1] * m[15] +
              m[4] * m[3] * m[13] +
              m[12] * m[1] * m[7] -
              m[12] * m[3] * m[5];

    inv[14] = -m[0] * m[5] * m[14] +
              m[0] * m[6] * m[13] +
              m[4] * m[1] * m[14] -
              m[4] * m[2] * m[13] -
              m[12] * m[1] * m[6] +
              m[12] * m[2] * m[5];

    inv[3] = -m[1] * m[6] * m[11] +
             m[1] * m[7] * m[10] +
             m[5] * m[2] * m[11] -
             m[5] * m[3] * m[10] -
             m[9] * m[2] * m[7] +
             m[9] * m[3] * m[6];

    inv[7] = m[0] * m[6] * m[11] -
             m[0] * m[7] * m[10] -
             m[4] * m[2] * m[11] +
             m[4] * m[3] * m[10] +
             m[8] * m[2] * m[7] -
             m[8] * m[3] * m[6];

    inv[11] = -m[0] * m[5] * m[11] +
             m[0] * m[7] * m[9] +
             m[4] * m[1] * m[11] -
             m[4] * m[3] * m[9] -
             m[8] * m[1] * m[7] +
             m[8] * m[3] * m[5];

    inv[15] = m[0] * m[5] * m[10] -
              m[0] * m[6] * m[9] -
              m[4] * m[1] * m[10] +
              m[4] * m[2] * m[9] +
              m[8] * m[1] * m[6] -
              m[8] * m[2] * m[5];

    float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    assert(det != 0.0f);

    det = 1.0f / det;

    std::array<float, 16> ret = {};
    for (int i = 0; i < 16; ++i) {
        ret[i] = inv[i] * det;
    }

    return ret;
}

std::string check_shader(GLuint handle)
{
    std::string ret;
    GLint params;
    glsafe(glGetShaderiv(handle, GL_COMPILE_STATUS, &params));
    if (params == GL_FALSE) {
        glsafe(glGetShaderiv(handle, GL_INFO_LOG_LENGTH, &params));
        ret.resize(params);
        glsafe(glGetShaderInfoLog(handle, params, &params, ret.data()));
    }
    return ret;
}

std::string check_program(GLuint handle)
{
    std::string ret;
    GLint params;
    glsafe(glGetProgramiv(handle, GL_LINK_STATUS, &params));
    if (params == GL_FALSE) {
        glsafe(glGetProgramiv(handle, GL_INFO_LOG_LENGTH, &params));
        ret.resize(params);
        glsafe(glGetProgramInfoLog(handle, params, &params, ret.data()));
    }
    return ret;
}

unsigned int init_shader(const std::string& shader_name, const char* vertex_shader, const char* fragment_shader)
{
    const GLuint vs_id = glCreateShader(GL_VERTEX_SHADER);
    glcheck();
    glsafe(glShaderSource(vs_id, 1, &vertex_shader, nullptr));
    glsafe(glCompileShader(vs_id));
    std::string res = check_shader(vs_id);
    if (!res.empty()) {
        glsafe(glDeleteShader(vs_id));
        throw std::runtime_error("LibVGCode: Unable to compile vertex shader:\n" + shader_name + "\n" + res + "\n");
    }

    const GLuint fs_id = glCreateShader(GL_FRAGMENT_SHADER);
    glcheck();
    glsafe(glShaderSource(fs_id, 1, &fragment_shader, nullptr));
    glsafe(glCompileShader(fs_id));
    res = check_shader(fs_id);
    if (!res.empty()) {
        glsafe(glDeleteShader(vs_id));
        glsafe(glDeleteShader(fs_id));
        throw std::runtime_error("LibVGCode: Unable to compile fragment shader:\n" + shader_name + "\n" + res + "\n");
    }

    const GLuint shader_id = glCreateProgram();
    glcheck();
    glsafe(glAttachShader(shader_id, vs_id));
    glsafe(glAttachShader(shader_id, fs_id));
    // Segment AABB proxy and option markers both feed attribute 0 as position.
    if (shader_name == "segments" || shader_name == "options" || shader_name == "inner_core_depth"
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
        || shader_name == "cog_marker" || shader_name == "tool_marker"
#endif
        ) {
        glsafe(glBindAttribLocation(shader_id, 0, "in_position"));
    }
    glsafe(glLinkProgram(shader_id));
    res = check_program(shader_id);
    if (!res.empty()) {
        glsafe(glDetachShader(shader_id, vs_id));
        glsafe(glDetachShader(shader_id, fs_id));
        glsafe(glDeleteShader(vs_id));
        glsafe(glDeleteShader(fs_id));
        glsafe(glDeleteProgram(shader_id));
        throw std::runtime_error("LibVGCode: Unable to link shader program:\n" + shader_name + "\n" + res + "\n");
    }

    glsafe(glDetachShader(shader_id, vs_id));
    glsafe(glDetachShader(shader_id, fs_id));
    glsafe(glDeleteShader(vs_id));
    glsafe(glDeleteShader(fs_id));
    return shader_id;
}

static void delete_textures(unsigned int& id)
{
    if (id != 0) {
        glsafe(glDeleteTextures(1, &id));
        id = 0;
    }
}

static void delete_buffers(unsigned int& id)
{
    if (id != 0) {
        glsafe(glDeleteBuffers(1, &id));
        id = 0;
    }
}

static void delete_framebuffers(unsigned int& id)
{
    if (id != 0) {
        glsafe(glDeleteFramebuffers(1, &id));
        id = 0;
    }
}

static const std::array<Color, size_t(EGCodeExtrusionRole::COUNT)> DEFAULT_EXTRUSION_ROLES_COLORS = { {
    { 230, 179, 179 }, // None
    { 255, 230,  77 }, // Perimeter
    { 255, 125,  56 }, // ExternalPerimeter
    {  31,  31, 255 }, // OverhangPerimeter
    { 176,  48,  41 }, // InternalInfill
    { 150,  84, 204 }, // SolidInfill
    { 240,  64,  64 }, // TopSolidInfill
    { 255, 140, 105 }, // Ironing
    {  77, 128, 186 }, // BridgeInfill
    { 255, 255, 255 }, // GapFill
    {   0, 135, 110 }, // Skirt
    {   0, 255,   0 }, // SupportMaterial
    {   0, 128,   0 }, // SupportMaterialInterface
    { 179, 227, 171 }, // WipeTower
    {  94, 209, 148 },  // Custom
    // ORCA
    { 102,  92, 199 }, // BottomSurface
    {  77, 128, 186 }, // InternalBridgeInfill
    {   0,  59, 110 }, // Brim
    {   0,  64,   0 }, // SupportTransition
    { 128, 128, 128 }, // Mixed
} };

static const std::array<Color, size_t(EOptionType::COUNT)> DEFAULT_OPTIONS_COLORS{ {
    {  56,  72, 155 }, // Travels
    { 255, 255,   0 }, // Wipes
    { 160,  96,  48 }, // Retractions (fallback option palette)
    {  73, 173, 207 }, // Unretractions
    { 230, 230, 230 }, // Seams
    { 193, 190,  99 }, // ToolChanges
    { 218, 148, 139 }, // ColorChanges
    {  82, 240, 131 }, // PausePrints
    { 226, 210,  67 }  // CustomGCodes
} };

#ifdef ENABLE_OPENGL_ES
static std::pair<size_t, size_t> width_height(size_t count)
{
    std::pair<size_t, size_t> ret;
    ret.first = std::min(count, OpenGLWrapper::max_texture_size());
    size_t rows_count = count / ret.first;
    if (count > rows_count * ret.first)
        ++rows_count;
    ret.second = std::min(rows_count, OpenGLWrapper::max_texture_size());
    return ret;
}

void ViewerImpl::TextureData::init(size_t vertices_count)
{
    if (vertices_count == 0)
        return;

    m_width = std::min(vertices_count, OpenGLWrapper::max_texture_size());
    size_t rows_count = vertices_count / m_width;
    if (vertices_count > rows_count * m_width)
        ++rows_count;
    m_height = std::min(rows_count, OpenGLWrapper::max_texture_size());
    m_count = rows_count / m_height;
    if (rows_count > m_count * m_height)
        ++m_count;

    const std::pair<size_t, size_t> test = width_height(vertices_count);
    assert(test.first == m_width);
    assert(test.second == m_height);

    m_tex_ids = std::vector<TexIds>(m_count);
}

void ViewerImpl::TextureData::set_positions(const std::vector<Vec3>& positions)
{
    if (m_count == 0)
        return;

    for (TexIds& ids : m_tex_ids) {
        delete_textures(ids.positions.first);
        ids.positions.second = 0;
    }

    m_positions_size = 0;

    if (positions.empty())
        return;

    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));
    int curr_unpack_alignment = 0;
    glsafe(glGetIntegerv(GL_UNPACK_ALIGNMENT, &curr_unpack_alignment));

    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, 1));

    const size_t tex_capacity = max_texture_capacity();
    size_t remaining = positions.size();
    for (size_t i = 0; i < m_count; ++i) {
        const auto [w, h] = width_height(std::min(remaining, tex_capacity));
        const size_t offset = i * tex_capacity;

        glsafe(glGenTextures(1, &m_tex_ids[i].positions.first));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_tex_ids[i].positions.first));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0));
        if (remaining >= tex_capacity) {
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB32F, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RGB, GL_FLOAT, &positions[offset]));
            m_tex_ids[i].positions.second = w * h;
        }
        else {
            // the last row is only partially fitted with data, send it separately
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB32F, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RGB, GL_FLOAT, nullptr));
            glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h - 1), GL_RGB, GL_FLOAT, &positions[offset]));
            glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, static_cast<GLsizei>(h - 1), static_cast<GLsizei>(remaining % w), 1, GL_RGB, GL_FLOAT, &positions[offset + w * (h - 1)]));
            m_tex_ids[i].positions.second = w * (h - 1) + remaining % w;
        }
        m_positions_size += m_tex_ids[i].positions.second * sizeof(Vec3);

        remaining = (remaining > tex_capacity) ? remaining - tex_capacity: 0;
    }

    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, curr_unpack_alignment));
}

void ViewerImpl::TextureData::set_heights_widths_angles(const std::vector<Vec3>& heights_widths_angles)
{
    if (m_count == 0)
        return;

    for (TexIds& ids : m_tex_ids) {
        delete_textures(ids.heights_widths_angles.first);
        ids.heights_widths_angles.second = 0;
    }

    m_height_width_angle_size = 0;

    if (heights_widths_angles.empty())
        return;

    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));
    int curr_unpack_alignment = 0;
    glsafe(glGetIntegerv(GL_UNPACK_ALIGNMENT, &curr_unpack_alignment));

    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, 1));

    const size_t tex_capacity = max_texture_capacity();
    size_t remaining = heights_widths_angles.size();
    for (size_t i = 0; i < m_count; ++i) {
        const auto [w, h] = width_height(std::min(remaining, tex_capacity));
        const size_t offset = i * tex_capacity;

        glsafe(glGenTextures(1, &m_tex_ids[i].heights_widths_angles.first));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_tex_ids[i].heights_widths_angles.first));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0));
        if (remaining >= tex_capacity) {
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB32F, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RGB, GL_FLOAT, &heights_widths_angles[offset]));
            m_tex_ids[i].heights_widths_angles.second = w * h;
        }
        else {
            // the last row is only partially fitted with data, send it separately
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB32F, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RGB, GL_FLOAT, nullptr));
            glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h - 1), GL_RGB, GL_FLOAT, &heights_widths_angles[offset]));
            glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, static_cast<GLsizei>(h - 1), static_cast<GLsizei>(remaining % w), 1, GL_RGB, GL_FLOAT, &heights_widths_angles[offset + w * (h - 1)]));
            m_tex_ids[i].heights_widths_angles.second = w * (h - 1) + remaining % w;
        }
        m_height_width_angle_size += m_tex_ids[i].heights_widths_angles.second * sizeof(Vec3);

        remaining = (remaining > tex_capacity) ? remaining - tex_capacity : 0;
    }

    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, curr_unpack_alignment));
}

void ViewerImpl::TextureData::set_colors(const std::vector<float>& colors)
{
    if (m_count == 0)
        return;

    for (TexIds& ids : m_tex_ids) {
        delete_textures(ids.colors.first);
        ids.colors.second = 0;
    }

    m_colors_size = 0;

    if (colors.empty())
        return;

    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));
    int curr_unpack_alignment = 0;
    glsafe(glGetIntegerv(GL_UNPACK_ALIGNMENT, &curr_unpack_alignment));

    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, 1));

    const size_t tex_capacity = max_texture_capacity();
    size_t remaining = colors.size();
    for (size_t i = 0; i < m_count; ++i) {
        const auto [w, h] = width_height(std::min(remaining, tex_capacity));
        const size_t offset = i * tex_capacity;

        glsafe(glGenTextures(1, &m_tex_ids[i].colors.first));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_tex_ids[i].colors.first));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0));
        if (remaining >= tex_capacity) {
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RED, GL_FLOAT, &colors[offset]));
            m_tex_ids[i].colors.second = w * h;
        }
        else {
            // the last row is only partially fitted with data, send it separately
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RED, GL_FLOAT, nullptr));
            glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h - 1), GL_RED, GL_FLOAT, &colors[offset]));
            glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, static_cast<GLsizei>(h - 1), static_cast<GLsizei>(remaining % w), 1, GL_RED, GL_FLOAT, &colors[offset + w * (h - 1)]));
            m_tex_ids[i].colors.second = w * (h - 1) + remaining % w;
        }
        m_colors_size += m_tex_ids[i].colors.second * sizeof(float);

        remaining = (remaining > tex_capacity) ? remaining - tex_capacity : 0;
    }

    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, curr_unpack_alignment));
}

void ViewerImpl::TextureData::set_enabled_segments(const std::vector<uint32_t>& enabled_segments)
{
    if (m_count == 0)
        return;

    for (TexIds& ids : m_tex_ids) {
        delete_textures(ids.enabled_segments.first);
        ids.enabled_segments.second = 0;
    }

    m_enabled_segments_size = 0;

    if (enabled_segments.empty())
        return;

    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));
    int curr_unpack_alignment = 0;
    glsafe(glGetIntegerv(GL_UNPACK_ALIGNMENT, &curr_unpack_alignment));

    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, 1));

    const size_t tex_capacity = max_texture_capacity();
    size_t curr_tex_id = 0;
    std::vector<uint32_t> curr_segments;
    for (size_t i = 0; i < enabled_segments.size(); ++i) {
        uint32_t seg = enabled_segments[i];
        const bool new_tex = static_cast<size_t>(seg) > (curr_tex_id + 1) * tex_capacity;
        if (!new_tex)
            curr_segments.push_back(seg - static_cast<uint32_t>(curr_tex_id * tex_capacity));
        if (i + 1 == enabled_segments.size() || new_tex) {
            const auto [w, h] = width_height(curr_segments.size());

            glsafe(glGenTextures(1, &m_tex_ids[curr_tex_id].enabled_segments.first));
            glsafe(glBindTexture(GL_TEXTURE_2D, m_tex_ids[curr_tex_id].enabled_segments.first));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0));
            if (curr_segments.size() == tex_capacity) {
                glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RED_INTEGER, GL_UNSIGNED_INT, curr_segments.data()));
                m_tex_ids[curr_tex_id].enabled_segments.second = w * h;
            }
            else {
                glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RED_INTEGER, GL_UNSIGNED_INT, nullptr));
                if (h == 1) {
                    glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, static_cast<GLsizei>(w), 1, 0, GL_RED_INTEGER, GL_UNSIGNED_INT, curr_segments.data()));
                    m_tex_ids[curr_tex_id].enabled_segments.second = w;
                }
                else {
                    // the last row is only partially fitted with data, send it separately
                    glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h - 1), GL_RED_INTEGER, GL_UNSIGNED_INT, curr_segments.data()));
                    glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, static_cast<GLsizei>(h - 1), static_cast<GLsizei>(curr_segments.size() % w), 1, GL_RED_INTEGER, GL_UNSIGNED_INT, &curr_segments[w * (h - 1)]));
                    m_tex_ids[curr_tex_id].enabled_segments.second = w * (h - 1) + curr_segments.size() % w;
                }
            }
            m_enabled_segments_size += m_tex_ids[curr_tex_id].enabled_segments.second * sizeof(uint32_t);
            if (new_tex) {
                curr_segments.clear();
                ++curr_tex_id;
                curr_segments.push_back(seg - static_cast<uint32_t>(curr_tex_id * tex_capacity));
            }
        }
    }

    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, curr_unpack_alignment));
}

void ViewerImpl::TextureData::set_enabled_options(const std::vector<uint32_t>& enabled_options)
{
    if (m_count == 0)
        return;

    for (TexIds& ids : m_tex_ids) {
        delete_textures(ids.enabled_options.first);
        ids.enabled_options.second = 0;
    }

    m_enabled_options_size = 0;

    if (enabled_options.empty())
        return;

    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));
    int curr_unpack_alignment = 0;
    glsafe(glGetIntegerv(GL_UNPACK_ALIGNMENT, &curr_unpack_alignment));

    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, 1));

    const size_t tex_capacity = max_texture_capacity();
    size_t curr_tex_id = 0;
    std::vector<uint32_t> curr_options;
    for (size_t i = 0; i < enabled_options.size(); ++i) {
        uint32_t opt = enabled_options[i];
        const bool new_tex = static_cast<size_t>(opt) > (curr_tex_id + 1) * tex_capacity;
        if (!new_tex)
            curr_options.push_back(opt - static_cast<uint32_t>(curr_tex_id * tex_capacity));
        if (i + 1 == enabled_options.size() || new_tex) {
            const auto [w, h] = width_height(curr_options.size());

            glsafe(glGenTextures(1, &m_tex_ids[curr_tex_id].enabled_options.first));
            glsafe(glBindTexture(GL_TEXTURE_2D, m_tex_ids[curr_tex_id].enabled_options.first));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0));
            if (curr_options.size() == tex_capacity) {
                glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RED_INTEGER, GL_UNSIGNED_INT, curr_options.data()));
                m_tex_ids[curr_tex_id].enabled_options.second = w * h;
            }
            else {
                glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, static_cast<GLsizei>(w), static_cast<GLsizei>(h), 0, GL_RED_INTEGER, GL_UNSIGNED_INT, nullptr));
                if (h == 1) {
                    glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, static_cast<GLsizei>(w), 1, 0, GL_RED_INTEGER, GL_UNSIGNED_INT, curr_options.data()));
                    m_tex_ids[curr_tex_id].enabled_options.second = w;
                }
                else {
                    // the last row is only partially fitted with data, send it separately
                    glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h - 1), GL_RED_INTEGER, GL_UNSIGNED_INT, curr_options.data()));
                    glsafe(glTexSubImage2D(GL_TEXTURE_2D, 0, 0, static_cast<GLsizei>(h - 1), static_cast<GLsizei>(curr_options.size() % w), 1, GL_RED_INTEGER, GL_UNSIGNED_INT, &curr_options[w * (h - 1)]));
                    m_tex_ids[curr_tex_id].enabled_options.second = w * (h - 1) + curr_options.size() % w;
                }
            }
            m_enabled_options_size += m_tex_ids[curr_tex_id].enabled_options.second * sizeof(uint32_t);
            if (new_tex) {
                curr_options.clear();
                ++curr_tex_id;
                curr_options.push_back(opt - static_cast<uint32_t>(curr_tex_id * tex_capacity));
            }
        }
    }

    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
    glsafe(glPixelStorei(GL_UNPACK_ALIGNMENT, curr_unpack_alignment));
}

void ViewerImpl::TextureData::reset()
{
    for (TexIds& ids : m_tex_ids) {
        delete_textures(ids.enabled_options.first);
        delete_textures(ids.enabled_segments.first);
        delete_textures(ids.colors.first);
        delete_textures(ids.heights_widths_angles.first);
        delete_textures(ids.positions.first);
    }
    m_tex_ids.clear();

    m_width = 0;
    m_height = 0;
    m_count = 0;

    m_positions_size = 0;
    m_height_width_angle_size = 0;
    m_colors_size = 0;
    m_enabled_segments_size = 0;
    m_enabled_options_size = 0;
}

std::pair<unsigned int, size_t> ViewerImpl::TextureData::get_positions_tex_id(size_t id) const
{
    assert(id < m_tex_ids.size());
    return m_tex_ids[id].positions;
}

std::pair<unsigned int, size_t> ViewerImpl::TextureData::get_heights_widths_angles_tex_id(size_t id) const
{
    assert(id < m_tex_ids.size());
    return m_tex_ids[id].heights_widths_angles;
}

std::pair<unsigned int, size_t> ViewerImpl::TextureData::get_colors_tex_id(size_t id) const
{
    assert(id < m_tex_ids.size());
    return m_tex_ids[id].colors;
}

std::pair<unsigned int, size_t> ViewerImpl::TextureData::get_enabled_segments_tex_id(size_t id) const
{
    assert(id < m_tex_ids.size());
    return m_tex_ids[id].enabled_segments;
}

std::pair<unsigned int, size_t> ViewerImpl::TextureData::get_enabled_options_tex_id(size_t id) const
{
    assert(id < m_tex_ids.size());
    return m_tex_ids[id].enabled_options;
}

size_t ViewerImpl::TextureData::get_enabled_segments_count() const
{
    size_t ret = 0;
    for (size_t i = 0; i < m_count; ++i) {
        ret += m_tex_ids[i].enabled_segments.second;
    }
    return ret;
}

size_t ViewerImpl::TextureData::get_enabled_options_count() const
{
    size_t ret = 0;
    for (size_t i = 0; i < m_count; ++i) {
        ret += m_tex_ids[i].enabled_options.second;
    }
    return ret;
}

size_t ViewerImpl::TextureData::get_used_gpu_memory() const
{
    size_t ret = 0;
    ret += m_positions_size;
    ret += m_height_width_angle_size;
    ret += m_colors_size;
    ret += m_enabled_segments_size;
    ret += m_enabled_options_size;
    return ret;
}
#endif // ENABLE_OPENGL_ES

ViewerImpl::ViewerImpl()
{
    reset_default_extrusion_roles_colors();
    reset_default_options_colors();
}

void ViewerImpl::init(const std::string& opengl_context_version)
{
    if (m_initialized)
        return;

    if (!OpenGLWrapper::load_opengl(opengl_context_version)) {
        if (OpenGLWrapper::is_valid_context())
            throw std::runtime_error("LibVGCode was unable to initialize the GLAD library.\n");
        else {
#ifdef ENABLE_OPENGL_ES
            throw std::runtime_error("LibVGCode requires an OpenGL ES context based on OpenGL ES 3.0 or higher.\n");
#else
            throw std::runtime_error("LibVGCode requires an OpenGL context based on OpenGL 3.2 or higher.\n");
#endif // ENABLE_OPENGL_ES
        }
    }

    // segments shader
#ifdef ENABLE_OPENGL_ES
    m_segments_shader_id = init_shader("segments", Segments_Vertex_Shader_ES, Segments_Fragment_Shader_ES);
#else
    m_segments_shader_id = init_shader("segments", Segments_Vertex_Shader, Segments_Fragment_Shader);
    m_inner_core_depth_shader_id = init_shader("inner_core_depth", InnerCoreDepth_Vertex_Shader, DepthOnly_Fragment_Shader);
    m_fast_preview_shader_id = init_shader("fast_preview", FastPreview_Vertex_Shader, FastPreview_Fragment_Shader);
    m_vanilla_tube_shader_id = init_shader("vanilla_tube", VanillaTube_Vertex_Shader, VanillaTube_Fragment_Shader);
    m_wireframe_conservative_shader_id = init_shader("proxy_wireframe_conservative",
        InnerCoreDepth_Vertex_Shader, ProxyWireframe_Fragment_Shader);
    m_wireframe_bounding_shader_id = init_shader("proxy_wireframe_bounding",
        Segments_Vertex_Shader, ProxyWireframe_Fragment_Shader);
    m_wireframe_vanilla_shader_id = init_shader("proxy_wireframe_vanilla",
        FastPreview_Vertex_Shader, ProxyWireframe_Fragment_Shader);
#endif // ENABLE_OPENGL_ES

    m_uni_segments_view_matrix_id            = glGetUniformLocation(m_segments_shader_id, "view_matrix");
    m_uni_segments_projection_matrix_id      = glGetUniformLocation(m_segments_shader_id, "projection_matrix");
    m_uni_segments_camera_position_id        = glGetUniformLocation(m_segments_shader_id, "camera_position");
    m_uni_segments_positions_tex_id          = glGetUniformLocation(m_segments_shader_id, "position_tex");
    m_uni_segments_height_width_angle_tex_id = glGetUniformLocation(m_segments_shader_id, "height_width_angle_tex");
    m_uni_segments_colors_tex_id             = glGetUniformLocation(m_segments_shader_id, "color_tex");
    m_uni_segments_color_order_tex_id        = glGetUniformLocation(m_segments_shader_id, "color_order_tex");
    m_uni_segments_segment_index_tex_id      = glGetUniformLocation(m_segments_shader_id, "chunk_index_tex");
    m_uni_segments_chunk_desc_tex_id         = glGetUniformLocation(m_segments_shader_id, "chunk_desc_tex");
    m_uni_segments_cap_radius_scale_id       = glGetUniformLocation(m_segments_shader_id, "u_cap_radius_scale");
    m_uni_segments_cross_section_id          = glGetUniformLocation(m_segments_shader_id, "u_cross_section");
    m_uni_segments_overlap_id                = glGetUniformLocation(m_segments_shader_id, "u_overlap");
    m_uni_segments_rect_chamfer_id           = glGetUniformLocation(m_segments_shader_id, "u_rect_chamfer");
    m_uni_segments_ambient_id                = glGetUniformLocation(m_segments_shader_id, "u_ambient");
    m_uni_segments_diffuse_id                = glGetUniformLocation(m_segments_shader_id, "u_diffuse");
    m_uni_segments_specular_id               = glGetUniformLocation(m_segments_shader_id, "u_specular");
    m_uni_segments_shininess_id              = glGetUniformLocation(m_segments_shader_id, "u_shininess");
    m_uni_segments_backlight_id              = glGetUniformLocation(m_segments_shader_id, "u_backlight");
    m_uni_segments_rim_id                    = glGetUniformLocation(m_segments_shader_id, "u_rim");
    m_uni_segments_window_reflection_id      = glGetUniformLocation(m_segments_shader_id, "u_window_reflection");
    m_uni_segments_screen_reflection_id      = glGetUniformLocation(m_segments_shader_id, "u_screen_space_reflection");
    m_uni_segments_screen_reflection_strength_id = glGetUniformLocation(m_segments_shader_id, "u_screen_space_reflection_strength");
    m_uni_segments_screen_reflection_max_distance_id = glGetUniformLocation(m_segments_shader_id, "u_screen_space_reflection_max_distance_mm");
    m_uni_segments_screen_reflection_top_normal_min_id = glGetUniformLocation(m_segments_shader_id, "u_screen_space_reflection_top_normal_min");
    m_uni_segments_screen_reflection_min_height_id = glGetUniformLocation(m_segments_shader_id, "u_screen_space_reflection_min_height_mm");
    m_uni_segments_screen_reflection_distance_falloff_power_id = glGetUniformLocation(m_segments_shader_id, "u_screen_space_reflection_distance_falloff_power");
    m_uni_segments_surface_grain_id          = glGetUniformLocation(m_segments_shader_id, "u_surface_grain");
    m_uni_segments_surface_grain_scale_id    = glGetUniformLocation(m_segments_shader_id, "u_surface_grain_scale_mm");
    m_uni_segments_surface_grain_strength_id = glGetUniformLocation(m_segments_shader_id, "u_surface_grain_strength");
    m_uni_segments_weld_bead_ripples_id      = glGetUniformLocation(m_segments_shader_id, "u_weld_bead_ripples");
    m_uni_segments_lod_min_bead_px_id         = glGetUniformLocation(m_segments_shader_id, "u_lod_min_bead_px");
    m_uni_segments_debug_chunk_tint_id        = glGetUniformLocation(m_segments_shader_id, "u_debug_chunk_tint");
    m_uni_segments_debug_highlight_chunk_start_id = glGetUniformLocation(m_segments_shader_id, "u_debug_highlight_chunk_start");
    m_uni_segments_individual_edge_sdf_id     = glGetUniformLocation(m_segments_shader_id, "u_individual_edge_sdf");
    m_uni_segments_profile_mode_id            = glGetUniformLocation(m_segments_shader_id, "u_profile_mode");
    m_uni_segments_tight_proxy_id             = glGetUniformLocation(m_segments_shader_id, "u_tight_proxy");
    m_uni_segments_instance_offset_id         = glGetUniformLocation(m_segments_shader_id, "u_instance_offset");
    m_uni_segments_prev_depth_tex_id          = glGetUniformLocation(m_segments_shader_id, "prev_depth_tex");
    m_uni_segments_use_depth_guard_id         = glGetUniformLocation(m_segments_shader_id, "u_use_depth_guard");
    m_uni_segments_inner_core_depth_tex_id    = glGetUniformLocation(m_segments_shader_id, "inner_core_depth_tex");
    m_uni_segments_inner_core_color_tex_id    = glGetUniformLocation(m_segments_shader_id, "inner_core_color_tex");
    m_uni_segments_use_inner_core_depth_guard_id = glGetUniformLocation(m_segments_shader_id, "u_use_inner_core_depth_guard");
    m_uni_segments_inverse_view_matrix_id     = glGetUniformLocation(m_segments_shader_id, "inverse_view_matrix");
    m_uni_segments_inverse_projection_matrix_id = glGetUniformLocation(m_segments_shader_id, "inverse_projection_matrix");
    m_uni_segments_viewport_origin_id         = glGetUniformLocation(m_segments_shader_id, "u_viewport_origin");
    m_uni_segments_px_per_mm_id               = glGetUniformLocation(m_segments_shader_id, "u_px_per_mm");
    m_uni_segments_fs_camera_position_id     = glGetUniformLocation(m_segments_shader_id, "u_camera_position");
    m_uni_segments_ray_steps_id              = glGetUniformLocation(m_segments_shader_id, "u_ray_steps");
    m_uni_segments_fs_view_matrix_id         = glGetUniformLocation(m_segments_shader_id, "view_matrix");
    m_uni_segments_fs_projection_matrix_id   = glGetUniformLocation(m_segments_shader_id, "projection_matrix");
    glcheck();
    assert(m_uni_segments_view_matrix_id != -1 &&
           m_uni_segments_projection_matrix_id != -1 &&
           m_uni_segments_camera_position_id != -1 &&
           m_uni_segments_positions_tex_id != -1 &&
           m_uni_segments_height_width_angle_tex_id != -1 &&
           m_uni_segments_colors_tex_id != -1 &&
           m_uni_segments_segment_index_tex_id != -1);
#ifndef ENABLE_OPENGL_ES
    assert(m_uni_segments_color_order_tex_id != -1 &&
           m_uni_segments_overlap_id != -1);
#endif // ENABLE_OPENGL_ES

#ifndef ENABLE_OPENGL_ES
    m_uni_inner_core_depth_view_matrix_id = glGetUniformLocation(m_inner_core_depth_shader_id, "view_matrix");
    m_uni_inner_core_depth_projection_matrix_id = glGetUniformLocation(m_inner_core_depth_shader_id, "projection_matrix");
    m_uni_inner_core_depth_positions_tex_id = glGetUniformLocation(m_inner_core_depth_shader_id, "position_tex");
    m_uni_inner_core_depth_height_width_angle_tex_id = glGetUniformLocation(m_inner_core_depth_shader_id, "height_width_angle_tex");
    m_uni_inner_core_depth_colors_tex_id = glGetUniformLocation(m_inner_core_depth_shader_id, "color_tex");
    m_uni_inner_core_depth_segment_index_tex_id = glGetUniformLocation(m_inner_core_depth_shader_id, "chunk_index_tex");
    m_uni_inner_core_depth_instance_offset_id = glGetUniformLocation(m_inner_core_depth_shader_id, "u_instance_offset");

    glcheck();
    assert(m_uni_inner_core_depth_view_matrix_id != -1 &&
           m_uni_inner_core_depth_projection_matrix_id != -1 &&
           m_uni_inner_core_depth_positions_tex_id != -1 &&
           m_uni_inner_core_depth_height_width_angle_tex_id != -1 &&
           m_uni_inner_core_depth_colors_tex_id != -1 &&
           m_uni_inner_core_depth_segment_index_tex_id != -1 &&
           m_uni_inner_core_depth_instance_offset_id != -1);

    m_uni_fast_preview_view_matrix_id = glGetUniformLocation(m_fast_preview_shader_id, "view_matrix");
    m_uni_fast_preview_projection_matrix_id = glGetUniformLocation(m_fast_preview_shader_id, "projection_matrix");
    m_uni_fast_preview_positions_tex_id = glGetUniformLocation(m_fast_preview_shader_id, "position_tex");
    m_uni_fast_preview_height_width_angle_tex_id = glGetUniformLocation(m_fast_preview_shader_id, "height_width_angle_tex");
    m_uni_fast_preview_color_tex_id = glGetUniformLocation(m_fast_preview_shader_id, "color_tex");
    m_uni_fast_preview_segment_index_tex_id = glGetUniformLocation(m_fast_preview_shader_id, "chunk_index_tex");
    m_uni_fast_preview_instance_offset_id = glGetUniformLocation(m_fast_preview_shader_id, "u_instance_offset");
    m_uni_fast_preview_camera_position_id = glGetUniformLocation(m_fast_preview_shader_id, "u_camera_position");
    m_uni_fast_preview_ambient_id = glGetUniformLocation(m_fast_preview_shader_id, "u_ambient");
    m_uni_fast_preview_diffuse_id = glGetUniformLocation(m_fast_preview_shader_id, "u_diffuse");
    m_uni_fast_preview_specular_id = glGetUniformLocation(m_fast_preview_shader_id, "u_specular");
    m_uni_fast_preview_shininess_id = glGetUniformLocation(m_fast_preview_shader_id, "u_shininess");
    m_uni_fast_preview_backlight_id = glGetUniformLocation(m_fast_preview_shader_id, "u_backlight");

    glcheck();
    assert(m_uni_fast_preview_view_matrix_id != -1 &&
           m_uni_fast_preview_projection_matrix_id != -1 &&
           m_uni_fast_preview_positions_tex_id != -1 &&
           m_uni_fast_preview_height_width_angle_tex_id != -1 &&
           m_uni_fast_preview_color_tex_id != -1 &&
           m_uni_fast_preview_segment_index_tex_id != -1 &&
           m_uni_fast_preview_instance_offset_id != -1 &&
           m_uni_fast_preview_camera_position_id != -1 &&
           m_uni_fast_preview_ambient_id != -1 &&
           m_uni_fast_preview_diffuse_id != -1 &&
           m_uni_fast_preview_specular_id != -1 &&
           m_uni_fast_preview_shininess_id != -1 &&
           m_uni_fast_preview_backlight_id != -1);

    m_uni_vanilla_tube_view_matrix_id = glGetUniformLocation(m_vanilla_tube_shader_id, "view_matrix");
    m_uni_vanilla_tube_projection_matrix_id = glGetUniformLocation(m_vanilla_tube_shader_id, "projection_matrix");
    m_uni_vanilla_tube_camera_position_id = glGetUniformLocation(m_vanilla_tube_shader_id, "camera_position");
    m_uni_vanilla_tube_positions_tex_id = glGetUniformLocation(m_vanilla_tube_shader_id, "position_tex");
    m_uni_vanilla_tube_height_width_angle_tex_id = glGetUniformLocation(m_vanilla_tube_shader_id, "height_width_angle_tex");
    m_uni_vanilla_tube_color_tex_id = glGetUniformLocation(m_vanilla_tube_shader_id, "color_tex");
    m_uni_vanilla_tube_segment_index_tex_id = glGetUniformLocation(m_vanilla_tube_shader_id, "segment_index_tex");
    m_uni_vanilla_tube_fast_ambient_id = glGetUniformLocation(m_vanilla_tube_shader_id, "u_fast_ambient");
    m_uni_vanilla_tube_fast_diffuse_id = glGetUniformLocation(m_vanilla_tube_shader_id, "u_fast_diffuse");
    m_uni_vanilla_tube_fast_specular_id = glGetUniformLocation(m_vanilla_tube_shader_id, "u_fast_specular");
    m_uni_vanilla_tube_fast_shininess_id = glGetUniformLocation(m_vanilla_tube_shader_id, "u_fast_shininess");

    glcheck();
    assert(m_uni_vanilla_tube_view_matrix_id != -1 &&
           m_uni_vanilla_tube_projection_matrix_id != -1 &&
           m_uni_vanilla_tube_camera_position_id != -1 &&
           m_uni_vanilla_tube_positions_tex_id != -1 &&
           m_uni_vanilla_tube_height_width_angle_tex_id != -1 &&
           m_uni_vanilla_tube_color_tex_id != -1 &&
           m_uni_vanilla_tube_segment_index_tex_id != -1 &&
           m_uni_vanilla_tube_fast_ambient_id != -1 &&
           m_uni_vanilla_tube_fast_diffuse_id != -1 &&
           m_uni_vanilla_tube_fast_specular_id != -1 &&
           m_uni_vanilla_tube_fast_shininess_id != -1);

    m_uni_wf_conserv_view_matrix_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "view_matrix");
    m_uni_wf_conserv_projection_matrix_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "projection_matrix");
    m_uni_wf_conserv_positions_tex_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "position_tex");
    m_uni_wf_conserv_height_width_angle_tex_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "height_width_angle_tex");
    m_uni_wf_conserv_segment_index_tex_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "chunk_index_tex");
    m_uni_wf_conserv_instance_offset_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "u_instance_offset");
    m_uni_wf_conserv_color_id = glGetUniformLocation(m_wireframe_conservative_shader_id, "u_color");

    m_uni_wf_bound_view_matrix_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "view_matrix");
    m_uni_wf_bound_projection_matrix_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "projection_matrix");
    m_uni_wf_bound_camera_position_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "camera_position");
    m_uni_wf_bound_positions_tex_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "position_tex");
    m_uni_wf_bound_height_width_angle_tex_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "height_width_angle_tex");
    m_uni_wf_bound_colors_tex_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "color_tex");
    m_uni_wf_bound_color_order_tex_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "color_order_tex");
    m_uni_wf_bound_segment_index_tex_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "chunk_index_tex");
    m_uni_wf_bound_chunk_desc_tex_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "chunk_desc_tex");
    m_uni_wf_bound_cross_section_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_cross_section");
    m_uni_wf_bound_overlap_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_overlap");
    m_uni_wf_bound_tight_proxy_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_tight_proxy");
    m_uni_wf_bound_individual_edge_sdf_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_individual_edge_sdf");
    m_uni_wf_bound_debug_highlight_chunk_start_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_debug_highlight_chunk_start");
    m_uni_wf_bound_instance_offset_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_instance_offset");
    m_uni_wf_bound_color_id = glGetUniformLocation(m_wireframe_bounding_shader_id, "u_color");

    m_uni_wf_vanilla_view_matrix_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "view_matrix");
    m_uni_wf_vanilla_projection_matrix_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "projection_matrix");
    m_uni_wf_vanilla_positions_tex_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "position_tex");
    m_uni_wf_vanilla_height_width_angle_tex_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "height_width_angle_tex");
    m_uni_wf_vanilla_color_tex_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "color_tex");
    m_uni_wf_vanilla_segment_index_tex_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "chunk_index_tex");
    m_uni_wf_vanilla_instance_offset_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "u_instance_offset");
    m_uni_wf_vanilla_color_id = glGetUniformLocation(m_wireframe_vanilla_shader_id, "u_color");
#endif // ENABLE_OPENGL_ES

    // Unit-cube AABB proxy for SDF capsule raymarching.
    m_segment_template.init();

    // options shader
#ifdef ENABLE_OPENGL_ES
    m_options_shader_id = init_shader("options", Options_Vertex_Shader_ES, Options_Fragment_Shader_ES);
#else
    m_options_shader_id = init_shader("options", Options_Vertex_Shader, Options_Fragment_Shader);
#endif // ENABLE_OPENGL_ES

    m_uni_options_view_matrix_id            = glGetUniformLocation(m_options_shader_id, "view_matrix");
    m_uni_options_projection_matrix_id      = glGetUniformLocation(m_options_shader_id, "projection_matrix");
    m_uni_options_positions_tex_id          = glGetUniformLocation(m_options_shader_id, "position_tex");
    m_uni_options_height_width_angle_tex_id = glGetUniformLocation(m_options_shader_id, "height_width_angle_tex");
    m_uni_options_colors_tex_id             = glGetUniformLocation(m_options_shader_id, "color_tex");
    m_uni_options_segment_index_tex_id      = glGetUniformLocation(m_options_shader_id, "segment_index_tex");
    m_uni_options_marker_absolute_mm_id     = glGetUniformLocation(m_options_shader_id, "marker_absolute_mm");
    m_uni_options_marker_size_factor_id      = glGetUniformLocation(m_options_shader_id, "marker_size_factor");
    m_uni_options_surface_grain_id           = glGetUniformLocation(m_options_shader_id, "u_surface_grain");
    m_uni_options_surface_grain_scale_id     = glGetUniformLocation(m_options_shader_id, "u_surface_grain_scale_mm");
    m_uni_options_surface_grain_strength_id  = glGetUniformLocation(m_options_shader_id, "u_surface_grain_strength");
    m_uni_options_ambient_id                 = glGetUniformLocation(m_options_shader_id, "u_ambient");
    m_uni_options_diffuse_id                 = glGetUniformLocation(m_options_shader_id, "u_diffuse");
    m_uni_options_specular_id                = glGetUniformLocation(m_options_shader_id, "u_specular");
    m_uni_options_shininess_id               = glGetUniformLocation(m_options_shader_id, "u_shininess");
    m_uni_options_backlight_id               = glGetUniformLocation(m_options_shader_id, "u_backlight");
    m_uni_options_rim_id                     = glGetUniformLocation(m_options_shader_id, "u_rim");
    m_uni_options_window_reflection_id       = glGetUniformLocation(m_options_shader_id, "u_window_reflection");
    glcheck();
    assert(m_uni_options_view_matrix_id != -1 &&
           m_uni_options_projection_matrix_id != -1 &&
           m_uni_options_positions_tex_id != -1 &&
           m_uni_options_height_width_angle_tex_id != -1 &&
           m_uni_options_colors_tex_id != -1 &&
           m_uni_options_segment_index_tex_id != -1 &&
           m_uni_options_marker_absolute_mm_id != -1 &&
           m_uni_options_marker_size_factor_id != -1);

    m_retract_option_template.init();

#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    // cog marker shader
#ifdef ENABLE_OPENGL_ES
    m_cog_marker_shader_id = init_shader("cog_marker", Cog_Marker_Vertex_Shader_ES, Cog_Marker_Fragment_Shader_ES);
#else
    m_cog_marker_shader_id = init_shader("cog_marker", Cog_Marker_Vertex_Shader, Cog_Marker_Fragment_Shader);
#endif // ENABLE_OPENGL_ES

    m_uni_cog_marker_world_center_position = glGetUniformLocation(m_cog_marker_shader_id, "world_center_position");
    m_uni_cog_marker_scale_factor          = glGetUniformLocation(m_cog_marker_shader_id, "scale_factor");
    m_uni_cog_marker_view_matrix           = glGetUniformLocation(m_cog_marker_shader_id, "view_matrix");
    m_uni_cog_marker_projection_matrix     = glGetUniformLocation(m_cog_marker_shader_id, "projection_matrix");
    glcheck();
    assert(m_uni_cog_marker_world_center_position != -1 &&
           m_uni_cog_marker_scale_factor != -1 &&
           m_uni_cog_marker_view_matrix != -1 &&
           m_uni_cog_marker_projection_matrix != -1);

    m_cog_marker.init(32, 1.0f);

    // tool marker shader
#ifdef ENABLE_OPENGL_ES
    m_tool_marker_shader_id = init_shader("tool_marker", Tool_Marker_Vertex_Shader_ES, Tool_Marker_Fragment_Shader_ES);
#else
    m_tool_marker_shader_id = init_shader("tool_marker", Tool_Marker_Vertex_Shader, Tool_Marker_Fragment_Shader);
#endif // ENABLE_OPENGL_ES

    m_uni_tool_marker_world_origin      = glGetUniformLocation(m_tool_marker_shader_id, "world_origin");
    m_uni_tool_marker_scale_factor      = glGetUniformLocation(m_tool_marker_shader_id, "scale_factor");
    m_uni_tool_marker_view_matrix       = glGetUniformLocation(m_tool_marker_shader_id, "view_matrix");
    m_uni_tool_marker_projection_matrix = glGetUniformLocation(m_tool_marker_shader_id, "projection_matrix");
    m_uni_tool_marker_color_base        = glGetUniformLocation(m_tool_marker_shader_id, "color_base");

    glcheck();
    assert(m_uni_tool_marker_world_origin != -1 &&
           m_uni_tool_marker_scale_factor != -1 &&
           m_uni_tool_marker_view_matrix != -1 &&
           m_uni_tool_marker_projection_matrix != -1 &&
           m_uni_tool_marker_color_base != -1);

    m_tool_marker.init(32, 2.0f, 4.0f, 1.0f, 8.0f);
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

    m_initialized = true;
}

void ViewerImpl::shutdown()
{
    reset();
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    m_tool_marker.shutdown();
    m_cog_marker.shutdown();
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    m_retract_option_template.shutdown();
    m_segment_template.shutdown();
    if (m_options_shader_id != 0) {
        glsafe(glDeleteProgram(m_options_shader_id));
        m_options_shader_id = 0;
    }
#ifndef ENABLE_OPENGL_ES
    if (m_inner_core_depth_shader_id != 0) {
        glsafe(glDeleteProgram(m_inner_core_depth_shader_id));
        m_inner_core_depth_shader_id = 0;
    }
    if (m_fast_preview_shader_id != 0) {
        glsafe(glDeleteProgram(m_fast_preview_shader_id));
        m_fast_preview_shader_id = 0;
    }
    if (m_vanilla_tube_shader_id != 0) {
        glsafe(glDeleteProgram(m_vanilla_tube_shader_id));
        m_vanilla_tube_shader_id = 0;
    }
    if (m_wireframe_conservative_shader_id != 0) {
        glsafe(glDeleteProgram(m_wireframe_conservative_shader_id));
        m_wireframe_conservative_shader_id = 0;
    }
    if (m_wireframe_bounding_shader_id != 0) {
        glsafe(glDeleteProgram(m_wireframe_bounding_shader_id));
        m_wireframe_bounding_shader_id = 0;
    }
    if (m_wireframe_vanilla_shader_id != 0) {
        glsafe(glDeleteProgram(m_wireframe_vanilla_shader_id));
        m_wireframe_vanilla_shader_id = 0;
    }
#endif // ENABLE_OPENGL_ES
    if (m_segments_shader_id != 0) {
        glsafe(glDeleteProgram(m_segments_shader_id));
        m_segments_shader_id = 0;
    }
    m_initialized = false;
    OpenGLWrapper::unload_opengl();
}

void ViewerImpl::reset()
{
    m_layers.reset();
    m_view_range.reset();
    m_extrusion_roles.reset();
    m_options.clear();
    m_used_extruders.clear();
    m_total_time = { 0.0f, 0.0f };
    m_travels_time = { 0.0f, 0.0f };
    m_vertices.clear();
    m_vertices_colors.clear();
    m_vertices_color_orders.clear();
    m_positions_cpu.clear();
    m_hwa_cpu.clear();
    m_render_vertex_sources.clear();
    m_collinear_render_runs.clear();
    m_collinear_run_at_source_edge.clear();
    m_debug_chunks.clear();
    m_debug_highlighted_chunk_start = -1;
    m_valid_lines_bitset.clear();
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    m_cog_marker.reset();
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

#ifdef ENABLE_OPENGL_ES
    m_texture_data.reset();
#else
    m_enabled_segments_count = 0;
    m_vanilla_segments_count = 0;
    m_enabled_options_count = 0;

    m_settings_used_for_ranges = std::nullopt;

    delete_textures(m_enabled_options_tex_id);
    delete_buffers(m_enabled_options_buf_id);
    delete_textures(m_chunk_desc_tex_id);
    delete_buffers(m_chunk_desc_buf_id);
    delete_textures(m_tight_proxy_tex_id);
    delete_buffers(m_tight_proxy_buf_id);
    delete_textures(m_tight_proxy_desc_tex_id);
    delete_buffers(m_tight_proxy_desc_buf_id);
    m_tight_proxy_count = 0;
    m_tight_proxy_bucket_offsets.clear();
    delete_textures(m_depth_guard_snapshot_tex_id);
    m_depth_guard_snapshot_w = 0;
    m_depth_guard_snapshot_h = 0;
    delete_framebuffers(m_inner_core_depth_fbo_id);
    delete_textures(m_inner_core_depth_snapshot_tex_id);
    delete_textures(m_inner_core_color_snapshot_tex_id);
    m_inner_core_depth_snapshot_w = 0;
    m_inner_core_depth_snapshot_h = 0;
    delete_textures(m_enabled_segments_tex_id);
    delete_buffers(m_enabled_segments_buf_id);
    delete_textures(m_vanilla_segments_tex_id);
    delete_buffers(m_vanilla_segments_buf_id);
    delete_textures(m_colors_tex_id);
    delete_buffers(m_colors_buf_id);
    delete_textures(m_color_order_tex_id);
    delete_buffers(m_color_order_buf_id);
    delete_textures(m_heights_widths_angles_tex_id);
    delete_buffers(m_heights_widths_angles_buf_id);
    delete_textures(m_positions_tex_id);
    delete_buffers(m_positions_buf_id);
#endif // ENABLE_OPENGL_ES
    m_edge_length_mm.clear();
}

// On some graphic cards texture buffers using GL_RGB32F format do not work, see:
// https://dev.prusa3d.com/browse/SPE-2411
// https://github.com/prusa3d/PrusaSlicer/issues/12908
// To let all drivers be happy, we use GL_RGBA32F format, so we need to add an extra (currently unused) float
// to position and heights_widths_angles vectors
using Vec4 = std::array<float, 4>;

static float position_distance_mm(const PathVertex& a, const PathVertex& b)
{
    const Vec3 delta = { b.position[0] - a.position[0], b.position[1] - a.position[1], b.position[2] - a.position[2] };
    return length(delta);
}

static constexpr float EXTRUSION_JUNCTION_EPSILON_MM = 0.1f;

// Last extrusion vertex before index i, skipping noop padding vertices.
static size_t find_prev_extrusion_vertex(size_t i, const std::vector<PathVertex>& vertices)
{
    if (i == 0)
        return static_cast<size_t>(-1);

    ptrdiff_t j = static_cast<ptrdiff_t>(i) - 1;
    while (j >= 0 && vertices[static_cast<size_t>(j)].type == EMoveType::Noop)
        --j;

    return (j >= 0 && vertices[static_cast<size_t>(j)].type == EMoveType::Extrude)
        ? static_cast<size_t>(j) : static_cast<size_t>(-1);
}

// Whether vertex i belongs to the same extrusion polyline as its predecessor (corners, noop bridges, duplicate points).
static bool extrusion_polyline_continues(size_t i, const std::vector<PathVertex>& vertices, const BitSet<>& valid_lines_bitset)
{
    if (i == 0 || vertices[i].type != EMoveType::Extrude)
        return false;

    const PathVertex& curr = vertices[i];

    if (vertices[i - 1].type == EMoveType::Extrude) {
        if (valid_lines_bitset[i - 1])
            return true;
        return position_distance_mm(vertices[i - 1], curr) < EXTRUSION_JUNCTION_EPSILON_MM;
    }

    if (vertices[i - 1].type == EMoveType::Noop) {
        const size_t prev_extr = find_prev_extrusion_vertex(i, vertices);
        if (prev_extr == static_cast<size_t>(-1))
            return false;
        const PathVertex& prev = vertices[prev_extr];
        const float dist_to_curr = position_distance_mm(prev, curr);
        const float dist_to_noop = position_distance_mm(prev, vertices[i - 1]);
        return dist_to_curr < EXTRUSION_JUNCTION_EPSILON_MM || dist_to_noop < EXTRUSION_JUNCTION_EPSILON_MM;
    }

    return false;
}

// Arc-length step from the previous connected extrusion vertex to i.
static float extrusion_polyline_step_mm(size_t i, const std::vector<PathVertex>& vertices, const BitSet<>& valid_lines_bitset)
{
    if (!extrusion_polyline_continues(i, vertices, valid_lines_bitset))
        return 0.0f;

    if (vertices[i - 1].type == EMoveType::Extrude && valid_lines_bitset[i - 1])
        return position_distance_mm(vertices[i - 1], vertices[i]);

    const size_t prev_extr = find_prev_extrusion_vertex(i, vertices);
    if (prev_extr != static_cast<size_t>(-1))
        return position_distance_mm(vertices[prev_extr], vertices[i]);

    return 0.0f;
}

static float edge_joint_angle_rad(size_t prev_edge, size_t next_edge,
                                  const std::vector<PathVertex>& vertices,
                                  const BitSet<>& valid_lines_bitset)
{
    if (prev_edge + 1 >= vertices.size() || next_edge + 1 >= vertices.size())
        return 0.0f;
    if (!valid_lines_bitset[prev_edge] || !valid_lines_bitset[next_edge])
        return 0.0f;
    if (vertices[prev_edge].type != EMoveType::Extrude ||
        vertices[prev_edge + 1].type != EMoveType::Extrude ||
        vertices[next_edge].type != EMoveType::Extrude ||
        vertices[next_edge + 1].type != EMoveType::Extrude)
        return 0.0f;

    const Vec3 prev_line = vertices[prev_edge + 1].position - vertices[prev_edge].position;
    const Vec3 this_line = vertices[next_edge + 1].position - vertices[next_edge].position;
    const float cross_xy = prev_line[0] * this_line[1] - prev_line[1] * this_line[0];
    const float dotp_xy  = prev_line[0] * this_line[0] + prev_line[1] * this_line[1];
    return std::atan2(cross_xy, dotp_xy);
}

// Shader hard cap (Shaders.hpp MAX_POLYLINE_VERTS). UI/settings clamp to this.
static constexpr uint32_t MAX_CHUNK_VERTICES_HARD = 24;
static constexpr float    CHUNK_HW_EPS            = 0.02f;
// Split polyline chunks at bends sharper than this (keeps SDF unions cheap).
// Was 5° — too aggressive, so Max chunk vertices rarely mattered. 20° still
// splits corners while letting straights / gentle arcs merge.
static constexpr float    CHUNK_SPLIT_ANGLE_RAD = 20.0f * (PI / 180.0f);

using UVec4 = std::array<uint32_t, 4>;

static bool chunk_hw_changed(const Vec4& a, const Vec4& b)
{
    return std::abs(a[0] - b[0]) > CHUNK_HW_EPS || std::abs(a[1] - b[1]) > CHUNK_HW_EPS;
}

// Overhangs / bridges: round bead that hangs below the layer while keeping the same top as Squeeze.
static bool is_hanging_circle_role(EGCodeExtrusionRole role)
{
    return role == EGCodeExtrusionRole::OverhangPerimeter
        || role == EGCodeExtrusionRole::BridgeInfill
        || role == EGCodeExtrusionRole::InternalBridgeInfill;
}

static bool hwa_hanging_circle(const Vec4& hwa)
{
    return (static_cast<int>(std::floor(hwa[3] + 0.001f)) & 4) != 0;
}

static void extract_pos_and_or_hwa(const std::vector<PathVertex>& vertices, float travels_radius, float wipes_radius, BitSet<>& valid_lines_bitset,
    std::vector<Vec4>* positions = nullptr, std::vector<Vec4>* heights_widths_angles = nullptr, bool update_bitset = false) {
  static constexpr const Vec3 ZERO = { 0.0f, 0.0f, 0.0f };
    if (positions == nullptr && heights_widths_angles == nullptr)
        return;
    if (vertices.empty())
        return;
    if (travels_radius <= 0.0f || wipes_radius <= 0.0f)
        return;

    if (positions != nullptr)
        positions->reserve(vertices.size());
    if (heights_widths_angles != nullptr)
        heights_widths_angles->reserve(vertices.size());

    float cumulative_path_mm = 0.0f;
    for (size_t i = 0; i < vertices.size(); ++i) {
        const PathVertex& v = vertices[i];
        const EMoveType move_type = v.type;
        const bool prev_line_valid = i > 0 && valid_lines_bitset[i - 1];
        const Vec3 prev_line = prev_line_valid ? v.position - vertices[i - 1].position : ZERO;
        const bool this_line_valid = i + 1 < vertices.size() &&
                                     vertices[i + 1].position != v.position &&
                                     vertices[i + 1].type == move_type &&
                                     move_type != EMoveType::Seam;
        const Vec3 this_line = this_line_valid ? vertices[i + 1].position - v.position : ZERO;

        if (this_line_valid) {
            // there is a valid path between point i and i+1.
        }
        else {
            // the connection is invalid, there should be no line rendered, ever
            if (update_bitset)
                valid_lines_bitset.reset(i);
        }


        if (positions != nullptr) {
            float path_mm = 0.0f;
            if (move_type == EMoveType::Extrude) {
                if (extrusion_polyline_continues(i, vertices, valid_lines_bitset))
                    cumulative_path_mm += extrusion_polyline_step_mm(i, vertices, valid_lines_bitset);
                else
                    cumulative_path_mm = 0.0f;
                path_mm = cumulative_path_mm;
            } else {
                cumulative_path_mm = 0.0f;
            }

            Vec4 position = { v.position[0], v.position[1], v.position[2], path_mm };
            if (move_type == EMoveType::Extrude) {
                // push down extrusion vertices by half height to render them at the right z
                position[2] -= 0.5f * v.height;
            }
            positions->emplace_back(position);
        }

        if (heights_widths_angles != nullptr) {
            float height = 0.0f;
            float width = 0.0f;
            if (v.is_travel()) {
                height = travels_radius;
                width  = travels_radius;
            }
            else if (v.is_wipe()) {
                height = wipes_radius;
                width  = wipes_radius;
            }
            else {
                height = v.height;
                width = v.width;
            }
            
            // Wipes are coplanar overlays, so retain their small camera-space
            // bias. Retract options are closed 3D meshes: a bias would pull
            // their whole volume in front of the associated extrusion instead
            // of allowing the normal depth test to resolve their intersection.
            float bias = 0.0f;
            if (v.is_wipe())
                bias = 0.05f;

            float joint_angle = 0.0f;
            if (prev_line_valid && this_line_valid) {
                const float cross = prev_line[0] * this_line[1] - prev_line[1] * this_line[0];
                const float dotp  = dot(prev_line, this_line);
                joint_angle = std::atan2(cross, dotp);
            }

            // Cap bits in w channel: integer part = flags, fractional part = z bias.
            // bit 0 -> free start, bit 1 -> free end, bit 2 -> hanging circle.
            int cap_bits = 0;
            if (move_type == EMoveType::Extrude) {
                const bool prev_extrusion = extrusion_polyline_continues(i, vertices, valid_lines_bitset);
                const bool next_extrusion = (i + 1 < vertices.size() && vertices[i + 1].type == EMoveType::Extrude) &&
                                            extrusion_polyline_continues(i + 1, vertices, valid_lines_bitset);
                if (!prev_extrusion)
                    cap_bits |= 1;
                if (!next_extrusion)
                    cap_bits |= 2;
                if (is_hanging_circle_role(v.role))
                    cap_bits |= 4;
            }

            heights_widths_angles->push_back({ height, width, joint_angle, float(cap_bits) + bias });
        }
    }
}

void ViewerImpl::load(GCodeInputData&& gcode_data)
{
    if (!m_initialized)
        return;

    if (gcode_data.vertices.empty())
        return;

    using LoadClock = std::chrono::steady_clock;
    const auto elapsed_ms = [](LoadClock::duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    };
    g_viewer_load_diagnostics = {};
    g_viewer_load_diagnostics.vertices = gcode_data.vertices.size();
    const auto total_begin = LoadClock::now();
    reset();
    const auto reset_end = LoadClock::now();
    g_viewer_load_diagnostics.reset_ms = elapsed_ms(reset_end - total_begin);

    m_vertices = std::move(gcode_data.vertices);
    m_tool_colors = std::move(gcode_data.tools_colors);
    m_color_print_colors = std::move(gcode_data.color_print_colors);
    m_vertices_colors.resize(m_vertices.size());

    m_settings.spiral_vase_mode = gcode_data.spiral_vase_mode;

    for (size_t i = 0; i < m_vertices.size(); ++i) {
        const PathVertex& v = m_vertices[i];

        m_layers.update(v, static_cast<uint32_t>(i));

        for (size_t j = 0; j < TIME_MODES_COUNT; ++j) {
            m_total_time[j] += v.times[j];
            if (v.type == EMoveType::Travel)
                m_travels_time[j] += v.times[j];
        }

        const EOptionType option_type = move_type_to_option(v.type);
        if (option_type != EOptionType::COUNT)
            m_options.emplace_back(option_type);

        if (v.type == EMoveType::Extrude) {
            m_extrusion_roles.add(v.role, v.times);

            auto estruder_it = m_used_extruders.find(v.extruder_id);
            if (estruder_it == m_used_extruders.end())
                estruder_it = m_used_extruders.insert({ v.extruder_id, std::vector<ColorPrint>() }).first;
            if (estruder_it->second.empty() || estruder_it->second.back().color_id != v.color_id) {
                const ColorPrint cp = { v.extruder_id, v.color_id, v.layer_id, m_total_time };
                estruder_it->second.emplace_back(cp);
            }
        }

        if (i > 0) {
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
            // updates calculation for center of gravity
            if (v.type == EMoveType::Extrude &&
                v.role != EGCodeExtrusionRole::Skirt &&
                v.role != EGCodeExtrusionRole::SupportMaterial &&
                v.role != EGCodeExtrusionRole::SupportMaterialInterface &&
                v.role != EGCodeExtrusionRole::WipeTower &&
                v.role != EGCodeExtrusionRole::Custom &&
                v.role != EGCodeExtrusionRole::Brim &&
                v.role != EGCodeExtrusionRole::SupportTransition) {
                m_cog_marker.update(0.5f * (v.position + m_vertices[i - 1].position), v.weight);
            }
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
        }
    }

    // Populate layer_duration for each vertex from the accumulated layer times
    for (PathVertex& v : m_vertices) {
        v.layer_duration = m_layers.get_layer_time(m_settings.time_mode, static_cast<size_t>(v.layer_id));
    }

    if (!m_layers.empty())
        m_layers.set_view_range(0, static_cast<uint32_t>(m_layers.count()) - 1);

    std::sort(m_options.begin(), m_options.end());
    m_options.erase(std::unique(m_options.begin(), m_options.end()), m_options.end());
    m_options.shrink_to_fit();

    // reset segments visibility bitset
    m_valid_lines_bitset = BitSet<>(m_vertices.size());
    m_valid_lines_bitset.setAll();

    if (m_settings.time_mode != ETimeMode::Normal && m_total_time[static_cast<size_t>(m_settings.time_mode)] == 0.0f)
        m_settings.time_mode = ETimeMode::Normal;

    const auto scan_end = LoadClock::now();
    g_viewer_load_diagnostics.scan_ms = elapsed_ms(scan_end - reset_end);

    // buffers to send to gpu
    // the last component is a dummy float to comply with GL_RGBA32F format
    std::vector<Vec4> positions;
    std::vector<Vec4> heights_widths_angles;
    positions.reserve(m_vertices.size());
    heights_widths_angles.reserve(m_vertices.size());
    extract_pos_and_or_hwa(m_vertices, m_travels_radius, m_wipes_radius, m_valid_lines_bitset, &positions, &heights_widths_angles, true);
    m_positions_cpu = positions;
    m_hwa_cpu       = heights_widths_angles;
    const auto extract_end = LoadClock::now();
    g_viewer_load_diagnostics.extract_ms = elapsed_ms(extract_end - scan_end);

    // Adjacent-vertex spacing is fixed geometry, not something that depends on
    // the currently visible layer range. Precompute it once here instead of
    // paying sqrt for every edge in view on every layer-slider move (see
    // update_enabled_entities).
    m_edge_length_mm.assign(m_vertices.empty() ? 0 : m_vertices.size() - 1, 0.0f);
    for (size_t i = 0; i + 1 < m_vertices.size(); ++i) {
        m_edge_length_mm[i] = position_distance_mm(m_vertices[i], m_vertices[i + 1]);
    }

    // Keep the G-code vertex stream untouched for statistics, selection and
    // intra-layer playback. For the renderer only, fold a run of exactly
    // collinear, visually identical G1 extrusions into one edge. Slicers often
    // split a long infill or wall into many short G1s (and the processor adds
    // zero-length duplicate vertices between them); evaluating every one as a
    // separate tight proxy is pure overhead. The conservative property checks
    // below deliberately retain any speed/flow/colour/geometry transition.
    m_render_vertex_sources.resize(m_vertices.size());
    std::iota(m_render_vertex_sources.begin(), m_render_vertex_sources.end(), 0u);
    m_collinear_render_runs.clear();
    m_collinear_run_at_source_edge.assign(m_vertices.size(), 0u);

    const auto same_float = [](float a, float b) {
        return std::abs(a - b) <= 1e-5f * std::max({ 1.0f, std::abs(a), std::abs(b) });
    };
    const auto same_render_properties = [&](const PathVertex& a, const PathVertex& b) {
        return a.type == b.type && a.role == b.role && a.layer_id == b.layer_id &&
               a.extruder_id == b.extruder_id && a.color_id == b.color_id &&
               same_float(a.height, b.height) && same_float(a.width, b.width) &&
               same_float(a.feedrate, b.feedrate) && same_float(a.actual_feedrate, b.actual_feedrate) &&
               same_float(a.mm3_per_mm, b.mm3_per_mm) && same_float(a.fan_speed, b.fan_speed) &&
               same_float(a.temperature, b.temperature) && same_float(a.pressure_advance, b.pressure_advance) &&
               same_float(a.acceleration, b.acceleration) && same_float(a.jerk, b.jerk);
    };
    const auto is_real_extrusion_edge = [&](uint32_t edge) {
        return edge + 1 < m_vertices.size() && m_valid_lines_bitset[edge] &&
               m_vertices[edge].type == EMoveType::Extrude &&
               m_vertices[edge + 1].type == EMoveType::Extrude &&
               m_edge_length_mm[edge] >= EXTRUSION_JUNCTION_EPSILON_MM;
    };
    const auto edges_connect = [&](uint32_t previous, uint32_t next) {
        if (!is_real_extrusion_edge(previous) || !is_real_extrusion_edge(next) ||
            next < previous + 1 ||
            position_distance_mm(m_vertices[previous + 1], m_vertices[next]) >= EXTRUSION_JUNCTION_EPSILON_MM ||
            !extrusion_polyline_continues(next, m_vertices, m_valid_lines_bitset))
            return false;
        for (uint32_t i = previous + 1; i < next; ++i) {
            if (m_vertices[i].type != EMoveType::Extrude ||
                m_edge_length_mm[i] >= EXTRUSION_JUNCTION_EPSILON_MM)
                return false;
        }
        return true;
    };
    // A role marks a distinct printed extrusion (for example a normal wall
    // followed by bridge filament).  It may share a G-code endpoint with the
    // previous role, but it must never become SDF neighbour context for it:
    // otherwise both chunks shade the same union with different colours.
    const auto same_extrusion_role = [&](uint32_t first, uint32_t second) {
        return m_vertices[first].type == m_vertices[second].type &&
               (!m_vertices[first].is_extrusion() || m_vertices[first].role == m_vertices[second].role);
    };
    const auto same_straight_direction = [&](uint32_t first, uint32_t second) {
        const Vec3 a = { m_positions_cpu[first + 1][0] - m_positions_cpu[first][0],
                         m_positions_cpu[first + 1][1] - m_positions_cpu[first][1],
                         m_positions_cpu[first + 1][2] - m_positions_cpu[first][2] };
        const Vec3 b = { m_positions_cpu[second + 1][0] - m_positions_cpu[second][0],
                         m_positions_cpu[second + 1][1] - m_positions_cpu[second][1],
                         m_positions_cpu[second + 1][2] - m_positions_cpu[second][2] };
        const float a2 = dot(a, a);
        const float b2 = dot(b, b);
        const float ab = dot(a, b);
        const Vec3 cross_ab = { a[1] * b[2] - a[2] * b[1],
                                a[2] * b[0] - a[0] * b[2],
                                a[0] * b[1] - a[1] * b[0] };
        // 0.05 degrees tolerates G-code decimal rounding, but is far tighter
        // than the normal 20 degree polyline-chunk bend threshold.
        constexpr float COLLINEAR_SINE = 8.726645e-4f;
        return ab > 0.0f && dot(cross_ab, cross_ab) <= COLLINEAR_SINE * COLLINEAR_SINE * a2 * b2;
    };

    std::vector<uint32_t> real_extrusion_edges;
    real_extrusion_edges.reserve(m_vertices.size());
    for (uint32_t i = 0; i + 1 < m_vertices.size(); ++i) {
        if (is_real_extrusion_edge(i))
            real_extrusion_edges.push_back(i);
    }

    const auto append_render_vertex = [&](uint32_t source_vertex) {
        m_positions_cpu.push_back(m_positions_cpu[source_vertex]);
        m_hwa_cpu.push_back(m_hwa_cpu[source_vertex]);
        m_render_vertex_sources.push_back(source_vertex);
    };
    for (size_t first_edge_index = 0; first_edge_index < real_extrusion_edges.size();) {
        const uint32_t first_edge = real_extrusion_edges[first_edge_index];
        const PathVertex& first_vertex = m_vertices[first_edge];
        size_t last_edge_index = first_edge_index;

        if (same_render_properties(first_vertex, m_vertices[first_edge + 1])) {
            while (last_edge_index + 1 < real_extrusion_edges.size()) {
                const uint32_t previous = real_extrusion_edges[last_edge_index];
                const uint32_t next = real_extrusion_edges[last_edge_index + 1];
                if (!edges_connect(previous, next) || !same_straight_direction(previous, next) ||
                    !same_render_properties(first_vertex, m_vertices[next]) ||
                    !same_render_properties(first_vertex, m_vertices[next + 1]))
                    break;
                ++last_edge_index;
            }
        }

        if (last_edge_index == first_edge_index) {
            ++first_edge_index;
            continue;
        }

        const uint32_t last_edge = real_extrusion_edges[last_edge_index];
        const bool has_before = first_edge_index > 0 &&
                                same_extrusion_role(real_extrusion_edges[first_edge_index - 1], first_edge) &&
                                edges_connect(real_extrusion_edges[first_edge_index - 1], first_edge);
        const bool has_after = last_edge_index + 1 < real_extrusion_edges.size() &&
                               same_extrusion_role(last_edge, real_extrusion_edges[last_edge_index + 1]) &&
                               edges_connect(last_edge, real_extrusion_edges[last_edge_index + 1]);

        if (has_before)
            append_render_vertex(real_extrusion_edges[first_edge_index - 1]);
        const uint32_t render_start = static_cast<uint32_t>(m_positions_cpu.size());
        append_render_vertex(first_edge);
        append_render_vertex(last_edge + 1);
        if (has_after)
            append_render_vertex(real_extrusion_edges[last_edge_index + 1] + 1);

        CollinearRenderRun run;
        run.first_source_edge = first_edge;
        run.last_source_edge = last_edge;
        run.source_edge_count = static_cast<uint32_t>(last_edge_index - first_edge_index + 1);
        run.render_start = render_start;
        run.extension_bits = (has_before ? 1u : 0u) | (has_after ? (1u << 3u) : 0u);
        const uint32_t run_id = static_cast<uint32_t>(m_collinear_render_runs.size() + 1);
        for (size_t edge_index = first_edge_index; edge_index <= last_edge_index; ++edge_index)
            m_collinear_run_at_source_edge[real_extrusion_edges[edge_index]] = run_id;
        m_collinear_render_runs.push_back(run);
        first_edge_index = last_edge_index + 1;
    }

    const auto coalesce_end = LoadClock::now();
    g_viewer_load_diagnostics.coalesce_ms = elapsed_ms(coalesce_end - extract_end);

    if (!positions.empty()) {
#ifdef ENABLE_OPENGL_ES
        m_texture_data.init(m_positions_cpu.size());
        // create and fill position textures
        m_texture_data.set_positions(m_positions_cpu);
        // create and fill height, width and angle textures
        m_texture_data.set_heights_widths_angles(m_hwa_cpu);
#else
        m_positions_tex_size = m_positions_cpu.size() * sizeof(Vec4);
        m_height_width_angle_tex_size = m_hwa_cpu.size() * sizeof(Vec4);

        int old_bound_texture = 0;
        glsafe(glGetIntegerv(GL_TEXTURE_BINDING_BUFFER, &old_bound_texture));

        // create and fill positions buffer
        glsafe(glGenBuffers(1, &m_positions_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_positions_buf_id));
        glsafe(glBufferData(GL_TEXTURE_BUFFER, m_positions_cpu.size() * sizeof(Vec4), m_positions_cpu.data(), GL_STATIC_DRAW));
        glsafe(glGenTextures(1, &m_positions_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_positions_tex_id));

        // create and fill height, width and angles buffer
        glsafe(glGenBuffers(1, &m_heights_widths_angles_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_heights_widths_angles_buf_id));
        glsafe(glBufferData(GL_TEXTURE_BUFFER, m_hwa_cpu.size() * sizeof(Vec4), m_hwa_cpu.data(), GL_DYNAMIC_DRAW));
        glsafe(glGenTextures(1, &m_heights_widths_angles_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_heights_widths_angles_tex_id));

        // create (but do not fill) colors buffer (data is set in update_colors())
        glsafe(glGenBuffers(1, &m_colors_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_colors_buf_id));
        glsafe(glGenTextures(1, &m_colors_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_colors_tex_id));

        // First-appearance colour ranks are uploaded with the display colours.
        glsafe(glGenBuffers(1, &m_color_order_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_color_order_buf_id));
        glsafe(glGenTextures(1, &m_color_order_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_color_order_tex_id));

        // create (but do not fill) enabled segments buffer (data is set in update_enabled_entities())
        glsafe(glGenBuffers(1, &m_enabled_segments_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_enabled_segments_buf_id));
        glsafe(glGenTextures(1, &m_enabled_segments_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_enabled_segments_tex_id));

        // Exact stock-libvgcode edge list used by the interactive tube mesh.
        glsafe(glGenBuffers(1, &m_vanilla_segments_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_vanilla_segments_buf_id));
        glsafe(glGenTextures(1, &m_vanilla_segments_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_vanilla_segments_tex_id));

        // create (but do not fill) chunk descriptor buffer (data is set in update_enabled_entities())
        glsafe(glGenBuffers(1, &m_chunk_desc_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_chunk_desc_buf_id));
        glsafe(glGenTextures(1, &m_chunk_desc_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_chunk_desc_tex_id));

        glsafe(glGenBuffers(1, &m_tight_proxy_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_tight_proxy_buf_id));
        glsafe(glGenTextures(1, &m_tight_proxy_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_tight_proxy_tex_id));
        glsafe(glGenBuffers(1, &m_tight_proxy_desc_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_tight_proxy_desc_buf_id));
        glsafe(glGenTextures(1, &m_tight_proxy_desc_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_tight_proxy_desc_tex_id));

        // create (but do not fill) enabled options buffer (data is set in update_enabled_entities())
        glsafe(glGenBuffers(1, &m_enabled_options_buf_id));
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_enabled_options_buf_id));
        glsafe(glGenTextures(1, &m_enabled_options_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_enabled_options_tex_id));

        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, 0));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, old_bound_texture));
#endif // ENABLE_OPENGL_ES
    }

    const auto gpu_init_end = LoadClock::now();
    g_viewer_load_diagnostics.gpu_init_ms = elapsed_ms(gpu_init_end - coalesce_end);

    update_view_full_range();
    m_view_range.set_visible(m_view_range.get_enabled());
    update_enabled_entities();
    const auto entities_end = LoadClock::now();
    update_colors();
    const auto colors_end = LoadClock::now();
    g_viewer_load_diagnostics.entities_total_ms = elapsed_ms(entities_end - gpu_init_end);
    g_viewer_load_diagnostics.colors_ms = elapsed_ms(colors_end - entities_end);
    g_viewer_load_diagnostics.total_ms = elapsed_ms(colors_end - total_begin);
    if (FILE* profile = open_viewer_load_profile()) {
        std::fprintf(profile,
            "vertices=%zu reset_ms=%.3f scan_ms=%.3f extract_ms=%.3f coalesce_ms=%.3f "
            "gpu_init_ms=%.3f entities_ms=%.3f collect_ms=%.3f chunks_ms=%.3f sort_ms=%.3f "
            "proxies_ms=%.3f upload_ms=%.3f colors_ms=%.3f total_ms=%.3f chunks=%zu proxies=%zu\n",
            g_viewer_load_diagnostics.vertices, g_viewer_load_diagnostics.reset_ms,
            g_viewer_load_diagnostics.scan_ms, g_viewer_load_diagnostics.extract_ms,
            g_viewer_load_diagnostics.coalesce_ms, g_viewer_load_diagnostics.gpu_init_ms,
            g_viewer_load_diagnostics.entities_total_ms, g_viewer_load_diagnostics.entities_collect_ms,
            g_viewer_load_diagnostics.entities_chunks_ms, g_viewer_load_diagnostics.entities_sort_ms,
            g_viewer_load_diagnostics.entities_proxies_ms, g_viewer_load_diagnostics.entities_upload_ms,
            g_viewer_load_diagnostics.colors_ms, g_viewer_load_diagnostics.total_ms,
            g_viewer_load_diagnostics.chunks, g_viewer_load_diagnostics.proxies);
        std::fclose(profile);
    }
}

void ViewerImpl::update_enabled_entities()
{
    if (m_vertices.empty()) {
        m_debug_chunks.clear();
        m_debug_highlighted_chunk_start = -1;
        return;
    }

    using ProfileClock = std::chrono::steady_clock;
    const auto profile_ms = [](ProfileClock::duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    };
    const auto entities_begin = ProfileClock::now();

    std::vector<UVec4>  enabled_chunks;
    std::vector<uint32_t> enabled_options;
    Interval range = m_view_range.get_visible();

    // when top layer only visualization is enabled, we need to render
    // all the toolpaths in the other layers as grayed, so extend the range
    // to contain them
    if (m_settings.top_layer_only_view_range)
        range[0] = m_view_range.get_full()[0];

    // to show the options at the current tool marker position we need to extend the range by one extra step
    if (m_vertices[range[1]].is_option() && range[1] < static_cast<uint32_t>(m_vertices.size()) - 1)
        ++range[1];

    if (m_settings.spiral_vase_mode) {
        // when spiral vase mode is enabled and only one layer is shown, extend the range by one step
        const Interval& layers_range = m_layers.get_view_range();
        if (layers_range[0] > 0 && layers_range[0] == layers_range[1])
            --range[0];
    }

    // Per-chunk descriptor, 4 RGBA32F texels consumed by the vertex shader:
    //   t0 = AABB min xyz, chunk-wide pruning radius
    //   t1 = AABB max xyz, min half-extent (eps/LOD scale)
    //   t2 = span-clip plane before (normal xyz, plane d)
    //   t3 = span-clip plane after
    // Precomputed here instead of re-derived by every one of the proxy cube's
    // 36 vertex-shader invocations per frame (which cost ~100 texel fetches
    // each) — same math the vertex shader used to run per-corner, just run
    // once per chunk instead. AABB is core-edges-only plus small collar/cap
    // margin extensions (NOT full core+ext span — that was tried and made
    // boxes so much bigger that overdraw cost more than the fetch savings
    // recouped). This intentionally does NOT make backward marching in the
    // fragment shader unreachable (see Shaders.hpp) — it's a straight
    // CPU-vs-VS relocation of the same box, not a box-sizing change.
    struct ChunkDesc { std::array<Vec4, 4> t; };
    std::vector<ChunkDesc> chunk_descs;
    std::vector<DebugChunkRecord> debug_chunks;
    const bool individual_edge_sdf = m_settings.extrusion_render.individual_edge_sdf;
    const bool skinny_chunk_sdf = m_settings.extrusion_render.skinny_chunk_sdf && !individual_edge_sdf;
    // Keep diagnostics meaningful on ES too, where the desktop depth guard is
    // not compiled but a parent-chunk list is still produced.
    constexpr size_t DEBUG_DEPTH_BUCKET_SIZE = 512;

    const float pad_unit = std::max(m_settings.extrusion_render.cap_radius_scale, 0.25f) * 0.12f + 0.02f;
    constexpr float JUNCTION_EPS2 = EXTRUSION_JUNCTION_EPSILON_MM * EXTRUSION_JUNCTION_EPSILON_MM;

    auto pos3 = [&](uint32_t i) -> Vec3 {
        const Vec4& p = m_positions_cpu[i];
        return { p[0], p[1], p[2] };
    };
    auto dist2 = [](const Vec3& a, const Vec3& b) {
        const Vec3 d = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
        return d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    };

    auto compute_desc = [&](uint32_t start, uint32_t count, uint32_t ext_before, uint32_t ext_after) -> ChunkDesc {
        const uint32_t v_start = start - ext_before;
        const uint32_t v_count = count + ext_before + ext_after;

        // Chunk-wide conservative pruning radius over core + ext vertices
        // (incl. the hanging-circle drop) — same formula the VS used.
        float chunk_re = 0.0f;
        for (uint32_t j = 0; j < v_count; ++j) {
            const Vec4& hwa = m_hwa_cpu[v_start + j];
            const float hwj = std::max(0.5f * hwa[1], 1e-6f);
            const float hhj = std::max(0.5f * hwa[0], 1e-6f);
            const float R = std::max(hwj, hhj);
            const bool hang = (static_cast<int>(std::floor(hwa[3] + 0.001f)) & 4) != 0;
            chunk_re = std::max(chunk_re, hang ? (2.0f * R - hhj) : R);
        }

        // AABB over the CORE edges only (kept deliberately tight — empty
        // pixels dominate cost when zoomed out; the collar/end extensions
        // below add the junction margins). A ray CAN still start inside the
        // solid at a chunk boundary (the box face cuts into a bead); the
        // fragment shader's backward-march handles that case at runtime
        // (see Shaders.hpp main()) — there is no separate CPU-side fixup.
        Vec3 bmin = { 1e20f, 1e20f, 1e20f };
        Vec3 bmax = { -1e20f, -1e20f, -1e20f };
        float min_half = 1e20f;
        for (uint32_t e = 0; e + 1 < count; ++e) {
            const uint32_t ia = start + e;
            const uint32_t ib = ia + 1;
            const Vec4& pa = m_positions_cpu[ia];
            const Vec4& pb = m_positions_cpu[ib];
            const Vec4& ha = m_hwa_cpu[ia];
            const Vec4& hb = m_hwa_cpu[ib];
            const float half_h = std::max(0.5f * std::max(ha[0], hb[0]), 1e-4f);
            const float half_w = std::max(0.5f * std::max(ha[1], hb[1]), 1e-4f);
            const int cap = static_cast<int>(std::floor(ha[3] + 0.001f)) | static_cast<int>(std::floor(hb[3] + 0.001f));
            const bool hanging = (cap & 4) != 0;
            const float hang_r = std::max(half_w, half_h);
            const float half_z = hanging ? std::max(half_h, 2.0f * hang_r - half_h) : half_h;
            const float pad = std::max(half_w, half_z) * pad_unit + 0.02f;
            for (int k = 0; k < 3; ++k) {
                const float ext_k = (k == 2) ? half_z : half_w;
                bmin[k] = std::min(bmin[k], std::min(pa[k], pb[k]) - ext_k - pad);
                bmax[k] = std::max(bmax[k], std::max(pa[k], pb[k]) + ext_k + pad);
            }
            min_half = std::min(min_half, std::min(half_w, half_h));
        }

        auto extend_box = [&](const Vec3& q) {
            for (int k = 0; k < 3; ++k) {
                bmin[k] = std::min(bmin[k], q[k] - (chunk_re + 0.05f));
                bmax[k] = std::max(bmax[k], q[k] + (chunk_re + 0.05f));
            }
        };
        auto norm3 = [](const Vec3& v) -> Vec3 {
            const float len = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            return len > 0.0f ? Vec3{ v[0] / len, v[1] / len, v[2] / len } : Vec3{ 0.0f, 0.0f, 0.0f };
        };

        // Span-clip planes through the shared boundary vertices, plus the
        // true-line-end margin extensions — ported verbatim from the vertex
        // shader so both chunks at a junction still derive the plane from the
        // same three global vertices (bit-exact seam).
        Vec4 clip_before = { 0.0f, 0.0f, 0.0f, 0.0f };
        Vec4 clip_after  = { 0.0f, 0.0f, 0.0f, 0.0f };
        {
            const Vec3 pb = pos3(start + count - 1);
            Vec3 pp = pb;
            for (uint32_t j = 1; j <= 6 && j <= count - 1; ++j) {
                pp = pos3(start + count - 1 - j);
                if (dist2(pp, pb) >= JUNCTION_EPS2) break;
            }
            Vec3 pn = pb;
            for (uint32_t j = 1; j <= ext_after; ++j) {
                pn = pos3(start + count - 1 + j);
                if (dist2(pn, pb) >= JUNCTION_EPS2) break;
            }
            const Vec3 din  = { pb[0] - pp[0], pb[1] - pp[1], pb[2] - pp[2] };
            const Vec3 dout = { pn[0] - pb[0], pn[1] - pb[1], pn[2] - pb[2] };
            const float din2  = din[0] * din[0] + din[1] * din[1] + din[2] * din[2];
            const float dout2 = dout[0] * dout[0] + dout[1] * dout[1] + dout[2] * dout[2];
            if (ext_after == 0 && din2 >= JUNCTION_EPS2) {
                const Vec3 nd = norm3(din);
                extend_box({ pb[0] + nd[0] * (1.5f * chunk_re + 0.05f),
                             pb[1] + nd[1] * (1.5f * chunk_re + 0.05f),
                             pb[2] + nd[2] * (1.5f * chunk_re + 0.05f) });
            }
            if (din2 >= JUNCTION_EPS2 && dout2 >= JUNCTION_EPS2) {
                const Vec3 ni = norm3(din);
                const Vec3 no = norm3(dout);
                const Vec3 s = { ni[0] + no[0], ni[1] + no[1], ni[2] + no[2] };
                const float s2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
                const Vec3 n = (s2 > 1e-6f) ? norm3(s) : ni;
                clip_after = { n[0], n[1], n[2], n[0] * pb[0] + n[1] * pb[1] + n[2] * pb[2] };
                extend_box({ pb[0] + no[0] * (1.5f * chunk_re + 0.05f),
                             pb[1] + no[1] * (1.5f * chunk_re + 0.05f),
                             pb[2] + no[2] * (1.5f * chunk_re + 0.05f) });
            }
        }
        {
            const Vec3 pb = pos3(start);
            Vec3 pn = pb;
            for (uint32_t j = 1; j <= 6 && j <= count - 1; ++j) {
                pn = pos3(start + j);
                if (dist2(pn, pb) >= JUNCTION_EPS2) break;
            }
            Vec3 pp = pb;
            for (uint32_t j = 1; j <= ext_before; ++j) {
                pp = pos3(start - j);
                if (dist2(pp, pb) >= JUNCTION_EPS2) break;
            }
            const Vec3 din  = { pb[0] - pp[0], pb[1] - pp[1], pb[2] - pp[2] };
            const Vec3 dout = { pn[0] - pb[0], pn[1] - pb[1], pn[2] - pb[2] };
            const float din2  = din[0] * din[0] + din[1] * din[1] + din[2] * din[2];
            const float dout2 = dout[0] * dout[0] + dout[1] * dout[1] + dout[2] * dout[2];
            if (ext_before == 0 && dout2 >= JUNCTION_EPS2) {
                const Vec3 nd = norm3(dout);
                extend_box({ pb[0] - nd[0] * (1.5f * chunk_re + 0.05f),
                             pb[1] - nd[1] * (1.5f * chunk_re + 0.05f),
                             pb[2] - nd[2] * (1.5f * chunk_re + 0.05f) });
            }
            if (din2 >= JUNCTION_EPS2 && dout2 >= JUNCTION_EPS2) {
                const Vec3 ni = norm3(din);
                const Vec3 no = norm3(dout);
                const Vec3 s = { ni[0] + no[0], ni[1] + no[1], ni[2] + no[2] };
                const float s2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
                const Vec3 n = (s2 > 1e-6f) ? norm3(s) : ni;
                clip_before = { n[0], n[1], n[2], n[0] * pb[0] + n[1] * pb[1] + n[2] * pb[2] };
                extend_box({ pb[0] - ni[0] * (1.5f * chunk_re + 0.05f),
                             pb[1] - ni[1] * (1.5f * chunk_re + 0.05f),
                             pb[2] - ni[2] * (1.5f * chunk_re + 0.05f) });
            }
        }

        ChunkDesc d;
        d.t[0] = { bmin[0], bmin[1], bmin[2], chunk_re };
        d.t[1] = { bmax[0], bmax[1], bmax[2], std::max(min_half, 1e-4f) };
        d.t[2] = clip_before;
        d.t[3] = clip_after;
        return d;
    };

    // ext_bits: 3-bit neighbor extension counts per side. The shader unions
    // those neighbor vertices into the chunk SDF: both chunks sharing a
    // junction then render the IDENTICAL union surface there, so the
    // overlapping end caps cannot z-fight, and the elbow blends smoothly even
    // across chunk splits.
    auto emit_chunk = [&](uint32_t start, uint32_t count, uint32_t ext_bits, uint32_t color_vertex,
                          uint32_t source_first_edge, uint32_t source_last_edge,
                          bool coalesced_straight_run) {
        if (count < 2 || start + count > m_positions_cpu.size())
            return;
        ChunkDesc desc = compute_desc(start, count, ext_bits & 7u, (ext_bits >> 3u) & 7u);
        uint32_t flags = color_vertex << 1u;
        if ((enabled_chunks.size() & 1u) != 0u)
            flags |= 1u;
        // Bit 30 identifies a single oriented raster proxy around this skinny
        // parent chunk. Bit 31 remains the existing per-edge tight proxy bit.
        if (skinny_chunk_sdf)
            flags |= 0x40000000u;
        const Vec3 a = pos3(start);
        const Vec3 b = pos3(start + count - 1);
        const Vec3 ab = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
        const float ab2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
        bool straight = ab2 > 1e-6f;
        const float max_deviation2 = 0.04f * desc.t[0][3] * desc.t[0][3];
        for (uint32_t i = start + 1; straight && i + 1 < start + count; ++i) {
            const Vec3 p = pos3(i);
            const float t = ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1] + (p[2] - a[2]) * ab[2]) / ab2;
            const Vec3 q = { a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2] };
            straight = dist2(p, q) <= max_deviation2;
        }
        if (straight)
            flags |= 0x80000000u;
        enabled_chunks.push_back({ start, count, ext_bits, flags });
        chunk_descs.push_back(desc);
        DebugChunkRecord debug;
        debug.render_start = start;
        debug.info.source_edges = { source_first_edge, source_last_edge };
        debug.info.render_start = start;
        debug.info.core_vertex_count = count;
        debug.info.sdf_vertex_count = count + (ext_bits & 7u) + ((ext_bits >> 3u) & 7u);
        debug.info.break_cause = ext_bits >> 6u;
        debug.info.coalesced_straight_run = coalesced_straight_run;
        debug_chunks.push_back(debug);
    };

    // Collect drawable edge starts using the same rules as the legacy per-segment path.
    struct EdgeStart { uint32_t idx; };
    std::vector<EdgeStart> edge_starts;
    edge_starts.reserve(range[1] - range[0]);

    for (size_t i = range[0]; i < range[1]; ++i) {
        const PathVertex& v = m_vertices[i];

        if (!m_valid_lines_bitset[i] && !v.is_option())
            continue;
        if (v.is_travel()) {
            if (!m_settings.options_visibility[size_t(EOptionType::Travels)])
                continue;
        }
        else if (v.is_wipe()) {
            if (!m_settings.options_visibility[size_t(EOptionType::Wipes)])
                continue;
        }
        else if (v.is_option()) {
            if (!m_settings.options_visibility[size_t(move_type_to_option(v.type))])
                continue;
        }
        else if (v.is_extrusion()) {
            if (!m_settings.extrusion_roles_visibility[size_t(v.role)])
                continue;
        }
        else
            continue;

        if (v.is_option()) {
            enabled_options.push_back(static_cast<uint32_t>(i));
            continue;
        }

        if (i + 1 >= m_vertices.size())
            continue;

        edge_starts.push_back({ static_cast<uint32_t>(i) });
    }
    const auto collect_end = ProfileClock::now();

#ifndef ENABLE_OPENGL_ES
    // Preserve the pre-coalescing list verbatim. SDF chunking may merge
    // collinear moves or bridge duplicate vertices; the stock raster preview
    // did neither and consumed precisely this one-index-per-edge stream.
    std::vector<uint32_t> vanilla_segments;
    vanilla_segments.reserve(edge_starts.size());
    for (const EdgeStart& edge : edge_starts)
        vanilla_segments.push_back(edge.idx);
#endif

    // Use a coalesced render edge only when its entire original G-code run is
    // visible. During intra-layer playback a partially revealed run keeps its
    // original edges, so the timeline remains exact instead of showing future
    // toolpath prematurely.
    std::vector<const CollinearRenderRun*> active_collinear_runs;
    if (!individual_edge_sdf && !m_collinear_render_runs.empty()) {
        std::vector<EdgeStart> uncoalesced_edges;
        uncoalesced_edges.reserve(edge_starts.size());
        for (size_t e = 0; e < edge_starts.size();) {
            const uint32_t source_edge = edge_starts[e].idx;
            const uint32_t run_lookup = source_edge < m_collinear_run_at_source_edge.size()
                ? m_collinear_run_at_source_edge[source_edge] : 0u;
            if (run_lookup != 0u) {
                const CollinearRenderRun& run = m_collinear_render_runs[run_lookup - 1u];
                const size_t run_end = e + run.source_edge_count;
                if (source_edge == run.first_source_edge && run_end <= edge_starts.size() &&
                    edge_starts[run_end - 1].idx == run.last_source_edge) {
                    active_collinear_runs.push_back(&run);
                    e = run_end;
                    continue;
                }
            }
            uncoalesced_edges.push_back(edge_starts[e]);
            ++e;
        }
        edge_starts = std::move(uncoalesced_edges);
    }

    const uint32_t max_chunk_vertices = individual_edge_sdf ? 2u : static_cast<uint32_t>(std::clamp(
        m_settings.extrusion_render.max_chunk_vertices, 1, static_cast<int>(MAX_CHUNK_VERTICES_HARD)));

    // The parent SDF can safely become useful again when its centreline stays
    // in a physically narrow strip. This is deliberately an oriented fit:
    // an axis-aligned X/Y box would split every long diagonal line despite it
    // being visually skinny. Include the bead diameter, not just centreline
    // error, so "2 mm" is a real upper bound on the visible strip.
    constexpr float SKINNY_CHUNK_MAX_WIDTH_MM = 2.0f;
    const auto fits_skinny_chunk = [&](uint32_t start, uint32_t count) {
        if (count < 2)
            return true;
        const Vec3 a = pos3(start);
        const Vec3 b = pos3(start + count - 1);
        const Vec3 ab = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
        const float ab2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
        if (ab2 < 1e-8f)
            return false;
        float max_perpendicular = 0.0f;
        float max_bead_width = 0.0f;
        for (uint32_t i = start; i < start + count; ++i) {
            const Vec3 p = pos3(i);
            const float t = std::clamp(((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1] +
                                        (p[2] - a[2]) * ab[2]) / ab2, 0.0f, 1.0f);
            const Vec3 q = { a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2] };
            max_perpendicular = std::max(max_perpendicular, std::sqrt(dist2(p, q)));
            max_bead_width = std::max(max_bead_width, m_hwa_cpu[i][1]);
        }
        return max_bead_width + 2.0f * max_perpendicular <= SKINNY_CHUNK_MAX_WIDTH_MM;
    };

    // Merge consecutive edges into polyline chunks.
    // Returns 0 when the chunk can extend; otherwise the break cause.
    // 1 = edge-index gap (skipped/interleaved vertex), 2 = sharp bend,
    // 3 = width/height change, 4 = max chunk verts, 5 = polyline broken
    // (invalid edge / no continuation), 6 = move-type change, 7 = extrusion
    // role change (a separate physical bead/material boundary), 8 = exceeds
    // the experimental 2 mm skinny-chunk strip.
    auto chunk_break_cause = [&](uint32_t chunk_start, uint32_t chunk_count,
                                 uint32_t prev_edge, uint32_t next_edge) -> uint32_t {
        if (chunk_count >= max_chunk_vertices)
            return 4u;
        const uint32_t last_v = chunk_start + chunk_count - 1;
        if (next_edge != last_v) {
            // GCodeProcessor emits a duplicate vertex at nearly every G1
            // boundary; the zero-length edge is invalid and would otherwise
            // shred every polyline into single-edge chunks. Bridge the gap
            // when every skipped vertex is a same-type duplicate sitting on
            // the path (the shader skips the degenerate edges).
            if (next_edge < last_v || next_edge - last_v + chunk_count >= max_chunk_vertices)
                return 1u;
            for (uint32_t v = last_v; v < next_edge; ++v) {
                if (m_vertices[v + 1].type != m_vertices[chunk_start].type ||
                    m_edge_length_mm[v] >= EXTRUSION_JUNCTION_EPSILON_MM)
                    return 1u;
            }
        }
        const uint32_t next_v = next_edge + 1;
        if (next_v >= m_positions_cpu.size())
            return 5u;
        if (!m_valid_lines_bitset[next_edge])
            return 5u;

        const PathVertex& previous_segment = m_vertices[prev_edge];
        const PathVertex& next_segment = m_vertices[next_edge];
        if (previous_segment.type != next_segment.type)
            return 6u;
        if (previous_segment.is_extrusion()) {
            // A change to BridgeInfill/OverhangPerimeter is not a smooth
            // centreline joint.  Keep both the parent chunk and its SDF
            // neighbour extension on their own side of the colour boundary.
            if (previous_segment.role != next_segment.role)
                return 7u;
            if (!extrusion_polyline_continues(next_v, m_vertices, m_valid_lines_bitset))
                return 5u;
            // Don't merge hanging-circle beads with normal cross-sections.
            if (hwa_hanging_circle(m_hwa_cpu[last_v]) != hwa_hanging_circle(m_hwa_cpu[next_v]))
                return 5u;
            // Compare actual drawable edges. Real G-code usually inserts a
            // zero-length duplicate edge between them, so next_edge - 1 is
            // invalid and made the old adjacent-index angle test return zero.
            const float joint = edge_joint_angle_rad(prev_edge, next_edge, m_vertices, m_valid_lines_bitset);
            if (std::abs(joint) >= CHUNK_SPLIT_ANGLE_RAD)
                return 2u;
            if (chunk_hw_changed(m_hwa_cpu[last_v], m_hwa_cpu[next_v]))
                return 3u;
        }
        if (skinny_chunk_sdf && !fits_skinny_chunk(chunk_start, next_edge + 2u - chunk_start))
            return 8u;
        return 0u;
    };

    for (size_t e = 0; e < edge_starts.size(); ++e) {
        const uint32_t start = edge_starts[e].idx;
        uint32_t count = 2;
        uint32_t break_cause = 0;

        while (e + 1 < edge_starts.size()) {
            const uint32_t prev_edge = edge_starts[e].idx;
            const uint32_t next_edge = edge_starts[e + 1].idx;
            break_cause = chunk_break_cause(start, count, prev_edge, next_edge);
            if (break_cause != 0)
                break;
            // Absorbs bridged duplicate vertices too (chunk spans start..next_edge+1).
            count = next_edge + 2 - start;
            ++e;
        }

        // Neighbor extension counts (3 bits each): walk past the boundary,
        // hopping zero-length duplicates, until ~2 bead-widths of real path
        // are covered (cap 7 vertices). A bead's surface near a junction is
        // shaped by every edge within its radius, and the shader's junction
        // overlap collar extends one bead radius past the boundary plane —
        // context must reach one radius further still, or the union's
        // terminal cap distorts the surface inside the collar.
        const PathVertex& sv = m_vertices[start];
        const uint32_t last_v = start + count - 1;
        const float reach_mm = 2.0f * std::max(m_hwa_cpu[start][0], m_hwa_cpu[start][1]);
        auto ext_count = [&](uint32_t boundary_v, bool backward) -> uint32_t {
            uint32_t ext = 0;
            float covered = 0.0f;
            uint32_t j = boundary_v;
            while (ext < 7 && covered < reach_mm) {
                if (backward ? (j == 0) : (j + 1 >= m_vertices.size()))
                    break;
                const uint32_t next = backward ? j - 1 : j + 1;
                const uint32_t neighbor_edge = backward ? next : j;
                if (m_vertices[neighbor_edge].type != sv.type ||
                    (sv.is_extrusion() && m_vertices[neighbor_edge].role != sv.role))
                    break;
                const float len = backward ? m_edge_length_mm[next] : m_edge_length_mm[j];
                if (len >= EXTRUSION_JUNCTION_EPSILON_MM) {
                    if (!m_valid_lines_bitset[backward ? next : j])
                        break;
                    if (sv.is_extrusion() &&
                        !extrusion_polyline_continues(backward ? j : next, m_vertices, m_valid_lines_bitset))
                        break;
                    covered += len;
                }
                j = next;
                ++ext;
            }
            return covered > 0.0f ? ext : 0;
        };
        uint32_t ext_before = (individual_edge_sdf || skinny_chunk_sdf) ? 0u : ext_count(start, true);
        uint32_t ext_after  = (individual_edge_sdf || skinny_chunk_sdf) ? 0u : ext_count(last_v, false);
        // The shader's per-ray edge mask is 32-bit: cap extended vertices at 32.
        const uint32_t ext_budget = count < 32u ? 32u - count : 0u;
        if (ext_before + ext_after > ext_budget) {
            ext_before = std::min(ext_before, ext_budget / 2u);
            ext_after  = std::min(ext_after, ext_budget - ext_before);
        }
        uint32_t ext_bits = ext_before | (ext_after << 3u);
        // Break cause kept in bits 6+ for future diagnostics (unused by shaders).
        ext_bits |= break_cause << 6u;
        emit_chunk(start, count, ext_bits, start, start, last_v - 1u, false);
    }

    // These have a core count of two no matter how many source G1 moves they
    // replace, so Max chunk vertices remains a bound on generic curved/path
    // chunks without needlessly splitting a mathematically identical line.
    for (const CollinearRenderRun* run : active_collinear_runs)
        emit_chunk(run->render_start, 2u, run->extension_bits, run->render_start,
                   run->first_source_edge, run->last_source_edge, true);
    const auto chunks_end = ProfileClock::now();

#ifndef ENABLE_OPENGL_ES
    // Depth-guard (see render_segments) needs top-down chunks only when more
    // than one draw bucket will be submitted. Avoid an O(n log n) sort during
    // every slider update for the common single-bucket case; it cannot affect
    // rendering there because the guard is disabled and all chunks are drawn
    // together.
    if (enabled_chunks.size() > DEPTH_GUARD_BUCKET_SIZE) {
        std::vector<uint32_t> order(enabled_chunks.size());
        std::iota(order.begin(), order.end(), 0u);
        std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
            return chunk_descs[a].t[1][2] > chunk_descs[b].t[1][2];
        });
        std::vector<UVec4> sorted_chunks(enabled_chunks.size());
        std::vector<ChunkDesc> sorted_descs(chunk_descs.size());
        std::vector<DebugChunkRecord> sorted_debug_chunks(debug_chunks.size());
        for (uint32_t i = 0; i < order.size(); ++i) {
            sorted_chunks[i] = enabled_chunks[order[i]];
            sorted_descs[i]  = chunk_descs[order[i]];
            sorted_debug_chunks[i] = debug_chunks[order[i]];
        }
        enabled_chunks = std::move(sorted_chunks);
        chunk_descs    = std::move(sorted_descs);
        debug_chunks   = std::move(sorted_debug_chunks);
    }
#endif // ENABLE_OPENGL_ES
    const auto sort_end = ProfileClock::now();

    for (size_t chunk_id = 0; chunk_id < debug_chunks.size(); ++chunk_id)
        debug_chunks[chunk_id].info.depth_bucket = chunk_id / DEBUG_DEPTH_BUCKET_SIZE;

#ifdef ENABLE_OPENGL_ES
    std::vector<uint32_t> enabled_segments_legacy;
    enabled_segments_legacy.reserve(enabled_chunks.size());
    for (const UVec4& c : enabled_chunks)
        enabled_segments_legacy.push_back(c[0]);
    m_texture_data.set_enabled_segments(enabled_segments_legacy);
    m_texture_data.set_enabled_options(enabled_options);
#else
    // Build one oriented proxy per non-degenerate core edge. It only bounds
    // rasterization: each proxy retains its parent's polyline index and
    // descriptor so the fragment shader evaluates the continuous parent SDF.
    // A one-edge SDF here would put a cap at every G-code edge, producing the
    // visible fish-scale/bead seams this proxy path is intended to avoid.
    std::vector<UVec4> tight_proxies;
    std::vector<ChunkDesc> tight_proxy_descs;
    m_tight_proxy_bucket_offsets.clear();
    m_tight_proxy_bucket_offsets.push_back(0);
    // chunk.b reserves its low six bits for parent SDF extension counts and
    // stores the tight proxy edge index in the remaining bits. Extremely large
    // G-code streams fall back to regular chunk proxies rather than truncating
    // an index and rendering incorrect geometry.
    constexpr uint32_t TIGHT_PROXY_EDGE_LIMIT = (uint32_t(1) << 26u);
    const auto proxies_begin = ProfileClock::now();
    if (m_positions_cpu.size() <= TIGHT_PROXY_EDGE_LIMIT) {
        for (size_t chunk_id = 0; chunk_id < enabled_chunks.size(); ++chunk_id) {
            const UVec4& chunk = enabled_chunks[chunk_id];
            const uint32_t first_edge = chunk[0];
            const uint32_t last_edge = chunk[0] + chunk[1] - 2;
            const size_t proxy_count_before = tight_proxies.size();
            for (uint32_t edge = first_edge; edge <= last_edge; ++edge) {
                const Vec4& a = m_positions_cpu[edge];
                const Vec4& b = m_positions_cpu[edge + 1];
                const float dx = b[0] - a[0];
                const float dy = b[1] - a[1];
                const float dz = b[2] - a[2];
                if (dx * dx + dy * dy + dz * dz <
                    EXTRUSION_JUNCTION_EPSILON_MM * EXTRUSION_JUNCTION_EPSILON_MM)
                    continue;
                const uint32_t proxy_bits = (edge << 6u) | (chunk[2] & 0x3fu);
                tight_proxies.push_back({ chunk[0], chunk[1], proxy_bits, chunk[3] | 0x80000000u });
                tight_proxy_descs.push_back(chunk_descs[chunk_id]);
            }
            debug_chunks[chunk_id].info.tight_proxy_count = tight_proxies.size() - proxy_count_before;
            if ((chunk_id + 1) % DEPTH_GUARD_BUCKET_SIZE == 0)
                m_tight_proxy_bucket_offsets.push_back(tight_proxies.size());
        }
    }
    if (m_tight_proxy_bucket_offsets.back() != tight_proxies.size())
        m_tight_proxy_bucket_offsets.push_back(tight_proxies.size());
    m_tight_proxy_count = tight_proxies.size();
    const auto proxies_end = ProfileClock::now();

    m_enabled_segments_count = enabled_chunks.size();
    m_vanilla_segments_count = vanilla_segments.size();
    m_enabled_options_count  = enabled_options.size();

    m_enabled_segments_tex_size = enabled_chunks.size() * sizeof(UVec4);
    m_vanilla_segments_tex_size = vanilla_segments.size() * sizeof(uint32_t);
    m_enabled_options_tex_size  = enabled_options.size() * sizeof(uint32_t);

    assert(m_enabled_segments_buf_id > 0);
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_enabled_segments_buf_id));
    if (!enabled_chunks.empty())
        glsafe(glBufferData(GL_TEXTURE_BUFFER, enabled_chunks.size() * sizeof(UVec4), enabled_chunks.data(), GL_STATIC_DRAW));
    else
        glsafe(glBufferData(GL_TEXTURE_BUFFER, 0, nullptr, GL_STATIC_DRAW));

    assert(m_vanilla_segments_buf_id > 0);
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_vanilla_segments_buf_id));
    glsafe(glBufferData(GL_TEXTURE_BUFFER, vanilla_segments.size() * sizeof(uint32_t),
                        vanilla_segments.empty() ? nullptr : vanilla_segments.data(), GL_STATIC_DRAW));

    assert(m_enabled_options_buf_id > 0);
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_enabled_options_buf_id));
    if (!enabled_options.empty())
        glsafe(glBufferData(GL_TEXTURE_BUFFER, enabled_options.size() * sizeof(uint32_t), enabled_options.data(), GL_STATIC_DRAW));
    else
        glsafe(glBufferData(GL_TEXTURE_BUFFER, 0, nullptr, GL_STATIC_DRAW));

    m_chunk_desc_tex_size = chunk_descs.size() * sizeof(ChunkDesc);
    assert(m_chunk_desc_buf_id > 0);
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_chunk_desc_buf_id));
    if (!chunk_descs.empty())
        glsafe(glBufferData(GL_TEXTURE_BUFFER, chunk_descs.size() * sizeof(ChunkDesc), chunk_descs.data(), GL_STATIC_DRAW));
    else
        glsafe(glBufferData(GL_TEXTURE_BUFFER, 0, nullptr, GL_STATIC_DRAW));

    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, 0));

    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_tight_proxy_buf_id));
    glsafe(glBufferData(GL_TEXTURE_BUFFER, tight_proxies.size() * sizeof(UVec4),
                        tight_proxies.empty() ? nullptr : tight_proxies.data(), GL_STATIC_DRAW));
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_tight_proxy_desc_buf_id));
    glsafe(glBufferData(GL_TEXTURE_BUFFER, tight_proxy_descs.size() * sizeof(ChunkDesc),
                        tight_proxy_descs.empty() ? nullptr : tight_proxy_descs.data(), GL_STATIC_DRAW));
    m_tight_proxy_tex_size = tight_proxies.size() * sizeof(UVec4);
    m_tight_proxy_desc_tex_size = tight_proxy_descs.size() * sizeof(ChunkDesc);
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, 0));
    const auto upload_end = ProfileClock::now();
    g_viewer_load_diagnostics.entities_collect_ms = profile_ms(collect_end - entities_begin);
    g_viewer_load_diagnostics.entities_chunks_ms = profile_ms(chunks_end - collect_end);
    g_viewer_load_diagnostics.entities_sort_ms = profile_ms(sort_end - chunks_end);
    g_viewer_load_diagnostics.entities_proxies_ms = profile_ms(proxies_end - proxies_begin);
    g_viewer_load_diagnostics.entities_upload_ms = profile_ms(upload_end - proxies_end);
    g_viewer_load_diagnostics.chunks = enabled_chunks.size();
    g_viewer_load_diagnostics.proxies = tight_proxies.size();
#endif // ENABLE_OPENGL_ES

    m_debug_chunks = std::move(debug_chunks);
    m_settings.update_enabled_entities = false;
}

static float encode_color(const Color& color) {
    const int r = static_cast<int>(color[0]);
    const int g = static_cast<int>(color[1]);
    const int b = static_cast<int>(color[2]);
    const int i_color = r << 16 | g << 8 | b;
    return static_cast<float>(i_color);
}


void ViewerImpl::update_colors_texture()
{
#if !defined(ENABLE_OPENGL_ES)
    if (m_colors_buf_id == 0)
        return;
#endif // ENABLE_OPENGL_ES

    const size_t top_layer_id = m_settings.top_layer_only_view_range ? m_layers.get_view_range()[1] : 0;
    const bool color_top_layer_only = m_view_range.get_full()[1] != m_view_range.get_visible()[1];

    // Based on current settings and slider position, we might want to render some
    // vertices as dark grey. Use either that or the normal color (from the cache).
    std::vector<float> colors(m_render_vertex_sources.size());
    assert(m_vertices_colors.size() == m_vertices.size());
    for (size_t i = 0; i < colors.size(); ++i) {
        const size_t source = m_render_vertex_sources[i];
        assert(source < m_vertices.size());
        colors[i] = (color_top_layer_only && m_vertices[source].layer_id < top_layer_id &&
                    (!m_settings.spiral_vase_mode || source != m_view_range.get_enabled()[0])) ?
                    encode_color(DUMMY_COLOR) : m_vertices_colors[source];
    }

    #ifdef ENABLE_OPENGL_ES
        if (!colors.empty())
            // update gpu buffer for colors
            m_texture_data.set_colors(colors);
    #else
        m_colors_tex_size = colors.size() * sizeof(float);

        // update gpu buffer for colors
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_colors_buf_id));
        glsafe(glBufferData(GL_TEXTURE_BUFFER, colors.size() * sizeof(float), colors.data(), GL_STATIC_DRAW));

        if (m_settings.extrusion_render.overlap == EExtrusionOverlap::NewOnTop) {
            // Keep a colour's depth rank stable for the complete G-code. When
            // the top-layer-only view dims an earlier path to DUMMY_COLOR, it
            // deliberately receives rank zero so identical dimmed paths meet
            // at exactly the same depth.
            std::vector<float> color_orders(colors.size(), 0.0f);
            for (size_t i = 0; i < colors.size(); ++i) {
                const size_t source = m_render_vertex_sources[i];
                color_orders[i] = colors[i] == m_vertices_colors[source] ? m_vertices_color_orders[source] : 0.0f;
            }

            m_color_order_tex_size = color_orders.size() * sizeof(float);
            glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_color_order_buf_id));
            glsafe(glBufferData(GL_TEXTURE_BUFFER, color_orders.size() * sizeof(float),
                color_orders.empty() ? nullptr : color_orders.data(), GL_STATIC_DRAW));
        }
        glsafe(glBindBuffer(GL_TEXTURE_BUFFER, 0));
    #endif // ENABLE_OPENGL_ES
}


void ViewerImpl::update_colors()
{


    if (!m_used_extruders.empty()) {
        // ensure that the number of defined tool colors matches the max id of the used extruders 
        const size_t max_used_extruder_id = 1 + static_cast<size_t>(m_used_extruders.rbegin()->first);
        const size_t tool_colors_size = m_tool_colors.size();
        if (m_tool_colors.size() < max_used_extruder_id) {
            for (size_t i = 0; i < max_used_extruder_id - tool_colors_size; ++i) {
                m_tool_colors.emplace_back(DUMMY_COLOR);
            }
        }
    }

    update_color_ranges();
    
    // Recalculate "normal" colors of all the vertices for current view settings.
    // If some part of the preview should be rendered in dark grey, it is taken
    // care of in update_colors_texture. That is to avoid the need to recalculate
    // the "normal" color on every slider move.
    for (size_t i = 0; i < m_vertices.size(); ++i)
        m_vertices_colors[i] = encode_color(get_marker_color(m_vertices[i]));

    m_vertices_color_orders.resize(m_vertices_colors.size(), 0.0f);
    std::unordered_map<uint32_t, size_t> first_seen_colors;
    first_seen_colors.reserve(std::min<size_t>(m_vertices_colors.size(), 256));
    for (size_t i = 0; i < m_vertices_colors.size(); ++i) {
        const uint32_t color = static_cast<uint32_t>(m_vertices_colors[i]);
        const auto [it, inserted] = first_seen_colors.emplace(color, first_seen_colors.size());
        m_vertices_color_orders[i] = static_cast<float>(it->second);
    }
    if (first_seen_colors.size() > 1) {
        const float scale = 0.001f / static_cast<float>(first_seen_colors.size() - 1);
        for (float& color_order : m_vertices_color_orders)
            color_order *= scale;
    }

    update_colors_texture();
    m_settings.update_colors = false;
}

void ViewerImpl::render(const Mat4x4& view_matrix, const Mat4x4& projection_matrix)
{
    if (m_frame_profiling_enabled) {
        m_last_frame_profile = {};
#ifndef ENABLE_OPENGL_ES
        // The preceding profiled frame resolves its queries before returning.
        // Starting a new one with live queries would make its result ambiguous.
        assert(m_frame_profile_queries.empty());
        m_frame_profile_uses_gpu_timers = false;
#endif // ENABLE_OPENGL_ES
    }

    if (m_settings.update_view_full_range)
        update_view_full_range();

    if (m_settings.update_enabled_entities)
        update_enabled_entities();

    if (m_settings.update_colors)
        update_colors();

    const Mat4x4 inv_view_matrix = inverse(view_matrix);
    const Vec3 camera_position = { inv_view_matrix[12], inv_view_matrix[13], inv_view_matrix[14] };
    render_segments(view_matrix, projection_matrix, camera_position, 0, std::numeric_limits<size_t>::max());

    const auto options_begin = std::chrono::steady_clock::now();
#ifndef ENABLE_OPENGL_ES
    if (m_frame_profiling_enabled && m_frame_profile_uses_gpu_timers) {
        glsafe(glGenQueries(1, &m_frame_profile_options_query));
        m_frame_profile_queries.push_back(m_frame_profile_options_query);
        glsafe(glBeginQuery(GL_TIME_ELAPSED, m_frame_profile_options_query));
    }
#endif // ENABLE_OPENGL_ES
    render_options(view_matrix, projection_matrix);
    if (m_frame_profiling_enabled) {
#ifndef ENABLE_OPENGL_ES
        if (m_frame_profile_uses_gpu_timers) {
            glsafe(glEndQuery(GL_TIME_ELAPSED));
            resolve_frame_profile_queries();
        } else
#endif // ENABLE_OPENGL_ES
        {
            glsafe(glFinish());
            m_last_frame_profile.options_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - options_begin).count();
        }
    }

#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    if (m_settings.options_visibility[size_t(EOptionType::ToolMarker)])
        render_tool_marker(view_matrix, projection_matrix);
    if (m_settings.options_visibility[size_t(EOptionType::CenterOfGravity)])
        render_cog_marker(view_matrix, projection_matrix);
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
}

ProgressiveRenderResult ViewerImpl::render_progressive(const Mat4x4& view_matrix,
                                                       const Mat4x4& projection_matrix,
                                                       size_t offset, size_t max_instances)
{
    if (m_settings.update_view_full_range)
        update_view_full_range();
    if (m_settings.update_enabled_entities)
        update_enabled_entities();
    if (m_settings.update_colors)
        update_colors();

    const Mat4x4 inv_view_matrix = inverse(view_matrix);
    const Vec3 camera_position = { inv_view_matrix[12], inv_view_matrix[13], inv_view_matrix[14] };
    const ProgressiveRenderResult result =
        render_segments(view_matrix, projection_matrix, camera_position, offset, std::max<size_t>(1, max_instances));
    if (result.complete) {
        render_options(view_matrix, projection_matrix);
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
        if (m_settings.options_visibility[size_t(EOptionType::ToolMarker)])
            render_tool_marker(view_matrix, projection_matrix);
        if (m_settings.options_visibility[size_t(EOptionType::CenterOfGravity)])
            render_cog_marker(view_matrix, projection_matrix);
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    }
    return result;
}

void ViewerImpl::render_fast_preview(const Mat4x4& view_matrix, const Mat4x4& projection_matrix)
{
#ifndef ENABLE_OPENGL_ES
    if (m_settings.update_view_full_range)
        update_view_full_range();
    if (m_settings.update_enabled_entities)
        update_enabled_entities();
    if (m_settings.update_colors)
        update_colors();

    const Mat4x4 inv_view_matrix = inverse(view_matrix);
    const Vec3 camera_position = { inv_view_matrix[12], inv_view_matrix[13], inv_view_matrix[14] };
    // A few configurations (notably skinny/chunk-debug modes) intentionally
    // do not produce a vanilla edge stream. Fall back to the settled SDF
    // renderer instead of presenting a blank or stale fast-preview buffer.
    if (m_vanilla_tube_shader_id == 0 || (m_tight_proxy_count == 0 && m_vanilla_segments_count == 0))
        render_segments(view_matrix, projection_matrix, camera_position, 0, std::numeric_limits<size_t>::max());
    else
        render_segments_fast_preview(view_matrix, projection_matrix, camera_position);
    render_options(view_matrix, projection_matrix);
#else
    (void)view_matrix;
    (void)projection_matrix;
#endif // ENABLE_OPENGL_ES
}

void ViewerImpl::set_view_type(EViewType type)
{
    m_settings.view_type = type;
    m_settings.update_colors = true;
}

void ViewerImpl::set_time_mode(ETimeMode mode)
{
    m_settings.time_mode = mode;
    m_settings.update_colors = true;
    // Update layer_duration for all vertices based on the new time mode
    for (PathVertex& v : m_vertices) {
        v.layer_duration = m_layers.get_layer_time(mode, static_cast<size_t>(v.layer_id));
    }
}

void ViewerImpl::set_layers_view_range(Interval::value_type min, Interval::value_type max)
{
    min = std::clamp<Interval::value_type>(min, 0, m_layers.count() - 1);
    max = std::clamp<Interval::value_type>(max, 0, m_layers.count() - 1);
    m_layers.set_view_range(min, max);
    // force immediate update of the full range
    update_view_full_range();
    m_view_range.set_visible(m_view_range.get_enabled());
    m_settings.update_enabled_entities = true;
    //m_settings.update_colors = true;
    update_colors_texture();
}

void ViewerImpl::toggle_top_layer_only_view_range()
{
    m_settings.top_layer_only_view_range = !m_settings.top_layer_only_view_range;
    update_view_full_range();
    m_view_range.set_visible(m_view_range.get_enabled());
    m_settings.update_enabled_entities = true;
    //m_settings.update_colors = true;
    update_colors_texture();
}

std::vector<ETimeMode> ViewerImpl::get_time_modes() const
{
    std::vector<ETimeMode> ret;
    for (size_t i = 0; i < TIME_MODES_COUNT; ++i) {
        if (std::accumulate(m_vertices.begin(), m_vertices.end(), 0.0f,
            [i](float a, const PathVertex& v) { return a + v.times[i]; }) > 0.0f)
            ret.push_back(static_cast<ETimeMode>(i));
    }
    return ret;
}

std::vector<uint8_t> ViewerImpl::get_used_extruders_ids() const
{
    std::vector<uint8_t> ret;
    ret.reserve(m_used_extruders.size());
    for (const auto& [id, colors] : m_used_extruders) {
        ret.emplace_back(id);
    }
    return ret;
}

size_t ViewerImpl::get_color_prints_count(uint8_t extruder_id) const
{
    const auto it = m_used_extruders.find(extruder_id);
    return (it == m_used_extruders.end()) ? 0 : it->second.size();
}

std::vector<ColorPrint> ViewerImpl::get_color_prints(uint8_t extruder_id) const
{
    const auto it = m_used_extruders.find(extruder_id);
    return (it == m_used_extruders.end()) ? std::vector<ColorPrint>() : it->second;
}

AABox ViewerImpl::get_bounding_box(const std::vector<EMoveType>& types) const
{
    Vec3 min = { FLT_MAX, FLT_MAX, FLT_MAX };
    Vec3 max = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
    for (const PathVertex& v : m_vertices) {
        if (std::find(types.begin(), types.end(), v.type) != types.end()) {
            for (int j = 0; j < 3; ++j) {
                min[j] = std::min(min[j], v.position[j]);
                max[j] = std::max(max[j], v.position[j]);
            }
        }
    }
    return { min, max };
}

AABox ViewerImpl::get_extrusion_bounding_box(const std::vector<EGCodeExtrusionRole>& roles) const
{
    Vec3 min = { FLT_MAX, FLT_MAX, FLT_MAX };
    Vec3 max = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
    for (const PathVertex& v : m_vertices) {
        if (v.is_extrusion() && std::find(roles.begin(), roles.end(), v.role) != roles.end()) {
            for (int j = 0; j < 3; ++j) {
              min[j] = std::min(min[j], v.position[j]);
              max[j] = std::max(max[j], v.position[j]);
            }
        }
    }
    return { min, max };
}

bool ViewerImpl::is_option_visible(EOptionType type) const
{
    return m_settings.options_visibility[size_t(type)];
}

void ViewerImpl::toggle_option_visibility(EOptionType type)
{
    m_settings.options_visibility[size_t(type)] = ! m_settings.options_visibility[size_t(type)];
    const Interval old_enabled_range = m_view_range.get_enabled();
    update_view_full_range();
    const Interval& new_enabled_range = m_view_range.get_enabled();
    if (old_enabled_range != new_enabled_range) {
        const Interval& visible_range = m_view_range.get_visible();
        if (old_enabled_range == visible_range)
            m_view_range.set_visible(new_enabled_range);
        else if (m_settings.top_layer_only_view_range && new_enabled_range[0] < visible_range[0])
            m_view_range.set_visible(new_enabled_range[0], visible_range[1]);
    }
    m_settings.update_enabled_entities = true;
    m_settings.update_colors = true;
}

bool ViewerImpl::is_extrusion_role_visible(EGCodeExtrusionRole role) const
{
    return m_settings.extrusion_roles_visibility[size_t(role)];
}

void ViewerImpl::toggle_extrusion_role_visibility(EGCodeExtrusionRole role)
{
    m_settings.extrusion_roles_visibility[size_t(role)] = ! m_settings.extrusion_roles_visibility[size_t(role)];
    update_view_full_range();
    m_settings.update_enabled_entities = true;
    m_settings.update_colors = true;
}

void ViewerImpl::set_extrusion_render_settings(const ExtrusionRenderSettings& settings)
{
    const int old_max_chunk = m_settings.extrusion_render.max_chunk_vertices;
    const float old_cap_radius_scale = m_settings.extrusion_render.cap_radius_scale;
    const EExtrusionOverlap old_overlap = m_settings.extrusion_render.overlap;
    const bool old_individual_edge_sdf = m_settings.extrusion_render.individual_edge_sdf;
    const bool old_skinny_chunk_sdf = m_settings.extrusion_render.skinny_chunk_sdf;
    m_settings.extrusion_render = settings;
    m_settings.extrusion_render.raymarch_steps = std::clamp(m_settings.extrusion_render.raymarch_steps, 6, 32);
    m_settings.extrusion_render.max_chunk_vertices = std::clamp(m_settings.extrusion_render.max_chunk_vertices, 1,
        static_cast<int>(MAX_CHUNK_VERTICES_HARD));
    m_settings.extrusion_render.cap_radius_scale = std::clamp(m_settings.extrusion_render.cap_radius_scale, 0.25f, 4.0f);
    m_settings.extrusion_render.overlap = static_cast<EExtrusionOverlap>(std::clamp(
        static_cast<int>(m_settings.extrusion_render.overlap), 0, 2));
    m_settings.extrusion_render.rect_chamfer = std::clamp(m_settings.extrusion_render.rect_chamfer, 0.0f, 1.0f);
    m_settings.extrusion_render.ambient   = std::clamp(m_settings.extrusion_render.ambient,   0.0f, 1.0f);
    m_settings.extrusion_render.diffuse   = std::clamp(m_settings.extrusion_render.diffuse,   0.0f, 2.0f);
    m_settings.extrusion_render.specular  = std::clamp(m_settings.extrusion_render.specular,  0.0f, 2.0f);
    m_settings.extrusion_render.shininess = std::clamp(m_settings.extrusion_render.shininess, 1.0f, 256.0f);
    m_settings.extrusion_render.backlight = std::clamp(m_settings.extrusion_render.backlight, 0.0f, 1.0f);
    m_settings.extrusion_render.rim       = std::clamp(m_settings.extrusion_render.rim,       0.0f, 1.0f);
    m_settings.extrusion_render.surface_grain_scale_mm = std::clamp(m_settings.extrusion_render.surface_grain_scale_mm, 0.002f, 1.0f);
    m_settings.extrusion_render.surface_grain_strength = std::clamp(m_settings.extrusion_render.surface_grain_strength, 0.0f, 0.05f);
    m_settings.extrusion_render.lod_min_bead_px = std::clamp(m_settings.extrusion_render.lod_min_bead_px, 0.0f, 300.0f);
    m_settings.extrusion_render.ssao_intensity = std::clamp(m_settings.extrusion_render.ssao_intensity, 0.0f, 1.0f);
    m_settings.extrusion_render.fast_preview_debounce_ms = std::clamp(
        m_settings.extrusion_render.fast_preview_debounce_ms, 0.0f, 1000.0f);
    m_settings.extrusion_render.fast_preview_fade_ms = std::clamp(
        m_settings.extrusion_render.fast_preview_fade_ms, 0.0f, 1000.0f);
    m_settings.extrusion_render.ssao_radius_mm = std::clamp(m_settings.extrusion_render.ssao_radius_mm, 0.05f, 40.0f);
    m_settings.extrusion_render.ssao_bias_mm = std::clamp(m_settings.extrusion_render.ssao_bias_mm, 0.0f, 2.0f);
    m_settings.extrusion_render.ssao_max_depth_mm = std::clamp(m_settings.extrusion_render.ssao_max_depth_mm, 0.05f, 40.0f);
    if (m_settings.extrusion_render.ssao_max_depth_mm < m_settings.extrusion_render.ssao_bias_mm + 0.01f)
        m_settings.extrusion_render.ssao_max_depth_mm = m_settings.extrusion_render.ssao_bias_mm + 0.01f;
    m_settings.extrusion_render.ssao_groove_strength = std::clamp(m_settings.extrusion_render.ssao_groove_strength, 0.0f, 3.0f);
    m_settings.extrusion_render.ssao_panel_radius_mm = std::clamp(m_settings.extrusion_render.ssao_panel_radius_mm, 1.0f, 40.0f);
    m_settings.extrusion_render.ssao_panel_max_depth_mm = std::clamp(m_settings.extrusion_render.ssao_panel_max_depth_mm, 0.1f, 40.0f);
    m_settings.extrusion_render.ssao_panel_strength = std::clamp(m_settings.extrusion_render.ssao_panel_strength, 0.0f, 3.0f);
    m_settings.extrusion_render.ssao_blur_sharpness = std::clamp(m_settings.extrusion_render.ssao_blur_sharpness, 0.25f, 16.0f);
    // A screen-space contact channel cannot yet distinguish the bed from all
    // low-Z preview geometry. Force legacy saved values off until it has an
    // explicit plate mask.
    m_settings.extrusion_render.ssao_bed_contact_strength = 0.0f;
    m_settings.extrusion_render.realistic_ssao_radius_min_px = std::clamp(m_settings.extrusion_render.realistic_ssao_radius_min_px, 1.0f, 64.0f);
    m_settings.extrusion_render.realistic_ssao_radius_max_px = std::clamp(m_settings.extrusion_render.realistic_ssao_radius_max_px,
        m_settings.extrusion_render.realistic_ssao_radius_min_px, 64.0f);
    m_settings.extrusion_render.realistic_ssao_depth_threshold_min = std::clamp(m_settings.extrusion_render.realistic_ssao_depth_threshold_min, 0.0f, 4.0f);
    m_settings.extrusion_render.realistic_ssao_depth_threshold_max = std::clamp(m_settings.extrusion_render.realistic_ssao_depth_threshold_max,
        m_settings.extrusion_render.realistic_ssao_depth_threshold_min + 0.0001f, 8.0f);
    m_settings.extrusion_render.realistic_ssao_intensity = std::clamp(m_settings.extrusion_render.realistic_ssao_intensity, 0.0f, 3.0f);
    m_settings.extrusion_render.realistic_ssao_falloff_power = std::clamp(m_settings.extrusion_render.realistic_ssao_falloff_power, 0.1f, 8.0f);
    m_settings.extrusion_render.realistic_ssao_normal_min = std::clamp(m_settings.extrusion_render.realistic_ssao_normal_min, -1.0f, 1.0f);
    m_settings.extrusion_render.realistic_ssao_normal_max = std::clamp(m_settings.extrusion_render.realistic_ssao_normal_max,
        m_settings.extrusion_render.realistic_ssao_normal_min + 0.001f, 1.0f);
    m_settings.extrusion_render.realistic_ssao_normal_rejection = std::clamp(m_settings.extrusion_render.realistic_ssao_normal_rejection, 0.0f, 1.0f);
    m_settings.extrusion_render.realistic_ssao_side_floor = std::clamp(m_settings.extrusion_render.realistic_ssao_side_floor, 0.0f, 1.0f);
    m_settings.extrusion_render.realistic_ssao_up_floor = std::clamp(m_settings.extrusion_render.realistic_ssao_up_floor, 0.0f, 1.0f);
    m_settings.extrusion_render.realistic_ssao_up_brightness_boost = std::clamp(m_settings.extrusion_render.realistic_ssao_up_brightness_boost, 0.0f, 1.0f);
    // Chunk list is rebuilt from CPU caches; not every frame, only when these
    // change (cap_radius_scale feeds the precomputed descriptor AABB padding).
    if (old_max_chunk != m_settings.extrusion_render.max_chunk_vertices ||
        old_cap_radius_scale != m_settings.extrusion_render.cap_radius_scale ||
        old_individual_edge_sdf != m_settings.extrusion_render.individual_edge_sdf ||
        old_skinny_chunk_sdf != m_settings.extrusion_render.skinny_chunk_sdf) {
        m_settings.update_enabled_entities = true;
        // Apply immediately so the slider is noticeable without waiting for the next render flag flush.
        update_enabled_entities();
    }
    if (old_overlap != m_settings.extrusion_render.overlap)
        update_colors_texture();
}

void ViewerImpl::resolve_frame_profile_queries()
{
#ifndef ENABLE_OPENGL_ES
    if (!m_frame_profile_uses_gpu_timers)
        return;

    auto elapsed_ms = [](unsigned int query) {
        GLuint64 elapsed_ns = 0;
        glsafe(glGetQueryObjectui64v(query, GL_QUERY_RESULT, &elapsed_ns));
        return static_cast<double>(elapsed_ns) * 1e-6;
    };

    m_last_frame_profile.inner_core_depth_ms = m_frame_profile_inner_core_query != 0 ?
        elapsed_ms(m_frame_profile_inner_core_query) : 0.0;
    m_last_frame_profile.depth_snapshot_ms = 0.0;
    m_last_frame_profile.nearest_bucket_ms = 0.0;
    m_last_frame_profile.guarded_buckets_ms = 0.0;
    for (size_t group = 0; group < m_frame_profile_group_queries.size(); ++group) {
        const double group_ms = elapsed_ms(m_frame_profile_group_queries[group]);
        if (m_last_frame_profile.buckets[group].first_bucket == 0)
            m_last_frame_profile.nearest_bucket_ms += group_ms;
        else
            m_last_frame_profile.guarded_buckets_ms += group_ms;
        m_last_frame_profile.buckets[group].render_ms = group_ms;
    }
    m_last_frame_profile.options_ms = m_frame_profile_options_query != 0 ?
        elapsed_ms(m_frame_profile_options_query) : 0.0;

    if (!m_frame_profile_queries.empty())
        glsafe(glDeleteQueries(static_cast<GLsizei>(m_frame_profile_queries.size()), m_frame_profile_queries.data()));
    m_frame_profile_queries.clear();
    m_frame_profile_group_queries.clear();
    m_frame_profile_inner_core_query = 0;
    m_frame_profile_options_query = 0;
    m_frame_profile_uses_gpu_timers = false;
#endif // ENABLE_OPENGL_ES
}

void ViewerImpl::set_retract_marker_settings(const RetractMarkerSettings& settings)
{
    m_settings.retract_marker = settings;
    m_settings.retract_marker.size_factor = std::clamp(m_settings.retract_marker.size_factor, 0.25f, 8.0f);
    m_settings.retract_marker.style = ERetractMarkerStyle::ExtrusionPuck;
    m_settings.update_colors = true;
}

void ViewerImpl::set_view_visible_range(Interval::value_type min, Interval::value_type max)
{
    // force update of the full range, to avoid clamping the visible range with full old values
    // when calling m_view_range.set_visible()
    update_view_full_range();
    m_view_range.set_visible(min, max);
    update_enabled_entities();
    //m_settings.update_colors = true;
    update_colors_texture();
}

float ViewerImpl::get_estimated_time_at(size_t id) const
{
    return std::accumulate(m_vertices.begin(), m_vertices.begin() + id + 1, 0.0f, 
        [this](float a, const PathVertex& v) { return a + v.times[static_cast<size_t>(m_settings.time_mode)]; });
}

bool ViewerImpl::get_coalesced_render_run(size_t source_edge, Interval& source_edges) const
{
    if (source_edge >= m_collinear_run_at_source_edge.size())
        return false;
    const uint32_t run_lookup = m_collinear_run_at_source_edge[source_edge];
    if (run_lookup == 0u)
        return false;
    const CollinearRenderRun& run = m_collinear_render_runs[run_lookup - 1u];
    source_edges = { run.first_source_edge, run.last_source_edge };
    return true;
}

bool ViewerImpl::get_extrusion_chunk_debug_info(size_t source_edge, ExtrusionChunkDebugInfo& info) const
{
    for (const DebugChunkRecord& record : m_debug_chunks) {
        const Interval& edges = record.info.source_edges;
        if (edges[0] <= source_edge && source_edge <= edges[1]) {
            info = record.info;
            return true;
        }
    }
    return false;
}

void ViewerImpl::set_debug_highlighted_chunk(size_t render_start)
{
    m_debug_highlighted_chunk_start = render_start <= static_cast<size_t>(std::numeric_limits<int>::max())
        ? static_cast<int>(render_start) : -1;
}

Color ViewerImpl::get_vertex_color(const PathVertex& v) const
{
    if (v.type == EMoveType::Noop)
        return DUMMY_COLOR;

    if ((v.is_wipe() && (m_settings.view_type != EViewType::Speed && m_settings.view_type != EViewType::ActualSpeed && m_settings.view_type != EViewType::Acceleration && m_settings.view_type != EViewType::Jerk)) || v.is_option())
        return get_option_color(move_type_to_option(v.type));

    switch (m_settings.view_type)
    {
    case EViewType::FeatureType:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : get_extrusion_role_color(v.role);
    }
    case EViewType::Height:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_height_range.get_color_at(v.height);
    }
    case EViewType::Width:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_width_range.get_color_at(v.width);
    }
    case EViewType::Speed:
    {
        return m_speed_range.get_color_at(v.feedrate);
    }
    case EViewType::ActualSpeed:
    {
        return m_actual_speed_range.get_color_at(v.actual_feedrate);
    }
    case EViewType::FanSpeed:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_fan_speed_range.get_color_at(v.fan_speed);
    }
    case EViewType::Temperature:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_temperature_range.get_color_at(v.temperature);
    }
// ORCA: Add Pressure Advance visualization support
    case EViewType::PressureAdvance:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_pressure_advance_range.get_color_at(v.pressure_advance);
    }
    // ORCA: Add Acceleration visualization support
    case EViewType::Acceleration:
    {
        return m_acceleration_range.get_color_at(v.acceleration);
    }
    // ORCA: Add Jerk visualization support
    case EViewType::Jerk:
    {
        return m_jerk_range.get_color_at(v.jerk);
    }
    case EViewType::VolumetricFlowRate:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_volumetric_rate_range.get_color_at(v.volumetric_rate());
    }
    case EViewType::ActualVolumetricFlowRate:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) : m_actual_volumetric_rate_range.get_color_at(v.actual_volumetric_rate());
    }
    case EViewType::LayerTimeLinear:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) :
            m_layer_time_range[0].get_color_at(m_layers.get_layer_time(m_settings.time_mode, static_cast<size_t>(v.layer_id)));
    }
    case EViewType::LayerTimeLogarithmic:
    {
        return v.is_travel() ? get_option_color(move_type_to_option(v.type)) :
            m_layer_time_range[1].get_color_at(m_layers.get_layer_time(m_settings.time_mode, static_cast<size_t>(v.layer_id)));
    }
    case EViewType::Tool:
    {
        assert(static_cast<size_t>(v.extruder_id) < m_tool_colors.size());
        return m_tool_colors[v.extruder_id];
    }
    case EViewType::Summary: // ORCA
    case EViewType::ColorPrint:
    {
        return m_layers.layer_contains_colorprint_options(static_cast<size_t>(v.layer_id)) ? DUMMY_COLOR :
            m_color_print_colors[static_cast<size_t>(v.color_id) % m_color_print_colors.size()];
    }
    default: { break; }
    }

    return DUMMY_COLOR;
}

Color ViewerImpl::get_marker_color(const PathVertex& v) const
{
    if (v.is_option() && m_settings.retract_marker.use_filament_color &&
        static_cast<size_t>(v.extruder_id) < m_tool_colors.size())
        return m_tool_colors[v.extruder_id];

    return get_vertex_color(v);
}

void ViewerImpl::set_tool_colors(const Palette& colors)
{
    m_tool_colors = colors;
    m_settings.update_colors = true;
}

void ViewerImpl::set_color_print_colors(const Palette& colors)
{
    m_color_print_colors = colors;
    m_settings.update_colors = true;
}

const Color& ViewerImpl::get_extrusion_role_color(EGCodeExtrusionRole role) const
{
    return m_extrusion_roles_colors[size_t(role)];
}

void ViewerImpl::set_extrusion_role_color(EGCodeExtrusionRole role, const Color& color)
{
    m_extrusion_roles_colors[size_t(role)] = color;
    m_settings.update_colors = true;
}

void ViewerImpl::reset_default_extrusion_roles_colors()
{
    m_extrusion_roles_colors = DEFAULT_EXTRUSION_ROLES_COLORS;
}

const Color& ViewerImpl::get_option_color(EOptionType type) const
{
    return m_options_colors[size_t(type)];
}

void ViewerImpl::set_option_color(EOptionType type, const Color& color)
{
    m_options_colors[size_t(type)] = color;
    m_settings.update_colors = true;
}

void ViewerImpl::reset_default_options_colors()
{
    m_options_colors = DEFAULT_OPTIONS_COLORS;
}

const ColorRange& ViewerImpl::get_color_range(EViewType type) const
{
    switch (type)
    {
    case EViewType::Height:                   { return m_height_range; }
    case EViewType::Width:                    { return m_width_range; }
    case EViewType::Speed:                    { return m_speed_range; }
    case EViewType::ActualSpeed:              { return m_actual_speed_range; }
    case EViewType::FanSpeed:                 { return m_fan_speed_range; }
    case EViewType::Temperature:              { return m_temperature_range; }
// ORCA: Add Pressure Advance visualization support
    case EViewType::PressureAdvance:          { return m_pressure_advance_range; }
    // ORCA: Add Acceleration visualization support
    case EViewType::Acceleration:             { return m_acceleration_range; }
    // ORCA: Add Jerk visualization support
    case EViewType::Jerk:                     { return m_jerk_range; }
    case EViewType::VolumetricFlowRate:       { return m_volumetric_rate_range; }
    case EViewType::ActualVolumetricFlowRate: { return m_actual_volumetric_rate_range; }
    case EViewType::LayerTimeLinear:          { return m_layer_time_range[0]; }
    case EViewType::LayerTimeLogarithmic:     { return m_layer_time_range[1]; }
    default:                                  { return ColorRange::DUMMY_COLOR_RANGE; }
    }
}

void ViewerImpl::set_color_range_palette(EViewType type, const Palette& palette)
{
    switch (type)
    {
    case EViewType::Height:                   { m_height_range.set_palette(palette);          break; }
    case EViewType::Width:                    { m_width_range.set_palette(palette);           break; }
    case EViewType::Speed:                    { m_speed_range.set_palette(palette);           break; }
    case EViewType::ActualSpeed:              { m_actual_speed_range.set_palette(palette);    break; }
    case EViewType::FanSpeed:                 { m_fan_speed_range.set_palette(palette);       break; }
    case EViewType::Temperature:              { m_temperature_range.set_palette(palette);     break; }
// ORCA: Add Pressure Advance visualization support
    case EViewType::PressureAdvance:          { m_pressure_advance_range.set_palette(palette); break; }
    // ORCA: Add Acceleration visualization support
    case EViewType::Acceleration:             { m_acceleration_range.set_palette(palette);     break; }
    // ORCA: Add Jerk visualization support
    case EViewType::Jerk:                     { m_jerk_range.set_palette(palette);             break; }
    case EViewType::VolumetricFlowRate:       { m_volumetric_rate_range.set_palette(palette); break; }
    case EViewType::ActualVolumetricFlowRate: { m_actual_volumetric_rate_range.set_palette(palette); break; }
    case EViewType::LayerTimeLinear:          { m_layer_time_range[0].set_palette(palette);   break; }
    case EViewType::LayerTimeLogarithmic:     { m_layer_time_range[1].set_palette(palette);   break; }
    default:                                  { break; }
    }
    m_settings.update_colors = true;
}

void ViewerImpl::set_travels_radius(float radius)
{
    m_travels_radius = std::clamp(radius, MIN_TRAVELS_RADIUS_MM, MAX_TRAVELS_RADIUS_MM);
    update_heights_widths();
}

void ViewerImpl::set_wipes_radius(float radius)
{
    m_wipes_radius = std::clamp(radius, MIN_WIPES_RADIUS_MM, MAX_WIPES_RADIUS_MM);
    update_heights_widths();
}

size_t ViewerImpl::get_used_cpu_memory() const
{
    size_t ret = sizeof(*this);
    ret += m_layers.size_in_bytes_cpu();
    ret += STDVEC_MEMSIZE(m_options, EOptionType);
    ret += m_used_extruders.size() * sizeof(std::map<uint8_t, ColorPrint>::value_type);
    ret += sizeof(m_extrusion_roles_colors);
    ret += sizeof(m_options_colors);
    ret += STDVEC_MEMSIZE(m_vertices, PathVertex);
    ret += m_valid_lines_bitset.size_in_bytes_cpu();
    ret += m_height_range.size_in_bytes_cpu();
    ret += m_width_range.size_in_bytes_cpu();
    ret += m_speed_range.size_in_bytes_cpu();
    ret += m_actual_speed_range.size_in_bytes_cpu();
    ret += m_fan_speed_range.size_in_bytes_cpu();
    ret += m_temperature_range.size_in_bytes_cpu();
    // ORCA: Add Pressure Advance visualization support
    ret += m_pressure_advance_range.size_in_bytes_cpu();
    // ORCA: Add Acceleration visualization support
    ret += m_acceleration_range.size_in_bytes_cpu();
    // ORCA: Add Jerk visualization support
    ret += m_jerk_range.size_in_bytes_cpu();
    ret += m_volumetric_rate_range.size_in_bytes_cpu();
    ret += m_actual_volumetric_rate_range.size_in_bytes_cpu();
    for (size_t i = 0; i < COLOR_RANGE_TYPES_COUNT; ++i) {
        ret += m_layer_time_range[i].size_in_bytes_cpu();
    }
    ret += STDVEC_MEMSIZE(m_tool_colors, Color);
    ret += STDVEC_MEMSIZE(m_color_print_colors, Color);
    return ret;
}

size_t ViewerImpl::get_used_gpu_memory() const
{
    size_t ret = 0;
    ret += m_segment_template.size_in_bytes_gpu();
    ret += m_retract_option_template.size_in_bytes_gpu();
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    ret += m_tool_marker.size_in_bytes_gpu();
    ret += m_cog_marker.size_in_bytes_gpu();
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
#ifdef ENABLE_OPENGL_ES
    ret += m_texture_data.get_used_gpu_memory();
#else
    ret += m_positions_tex_size;
    ret += m_height_width_angle_tex_size;
    ret += m_colors_tex_size;
    ret += m_color_order_tex_size;
    ret += m_enabled_segments_tex_size;
    ret += m_vanilla_segments_tex_size;
    ret += m_enabled_options_tex_size;
    ret += m_chunk_desc_tex_size;
#endif // ENABLE_OPENGL_ES
    return ret;
}

static bool is_visible(const PathVertex& v, const Settings& settings)
{
    const EOptionType option_type = move_type_to_option(v.type);
    try
    {
        return (option_type == EOptionType::COUNT) ?
            (v.type == EMoveType::Extrude) ? settings.extrusion_roles_visibility[size_t(v.role)] : false :
            settings.options_visibility[size_t(option_type)];
    }
    catch (...)
    {
        return false;
    }
}

void ViewerImpl::update_view_full_range()
{
    const Interval& layers_range = m_layers.get_view_range();
    const bool travels_visible = m_settings.options_visibility[size_t(EOptionType::Travels)];
    const bool wipes_visible   = m_settings.options_visibility[size_t(EOptionType::Wipes)];

    // Seek directly to the layer's first vertex (cached by Layers at load time)
    // instead of scanning from vertex 0 on every slider move — on a large print
    // that scan dominated the cost of dragging the layer-visibility slider.
    const size_t seek_idx = std::min(static_cast<size_t>(m_layers.get_layer_start_vertex(layers_range[0])), m_vertices.size());
    auto first_it = m_vertices.begin() + seek_idx;
    while (first_it != m_vertices.end() &&
           (first_it->layer_id < layers_range[0] || !is_visible(*first_it, m_settings))) {
        ++first_it;
    }

    // If the first vertex is an extrusion, add an extra step to properly detect the first segment
    if (first_it != m_vertices.begin() && first_it != m_vertices.end() && first_it->type == EMoveType::Extrude)
        --first_it;

    if (first_it == m_vertices.end())
        m_view_range.set_full(Range());
    else {
        if (travels_visible || wipes_visible) {
            // if the global range starts with a travel/wipe move, extend it to the travel/wipe start
            while (first_it != m_vertices.begin() &&
                   ((travels_visible && first_it->is_travel()) ||
                    (wipes_visible && first_it->is_wipe()))) {
                --first_it;
            }
        }

        auto last_it = first_it;
        while (last_it != m_vertices.end() && last_it->layer_id <= layers_range[1]) {
            ++last_it;
        }
        if (last_it != first_it)
            --last_it;

        // remove disabled trailing options, if any 
        auto rev_first_it = std::make_reverse_iterator(first_it);
        if (rev_first_it != m_vertices.rbegin())
            --rev_first_it;
        auto rev_last_it = std::make_reverse_iterator(last_it);
        if (rev_last_it != m_vertices.rbegin())
            --rev_last_it;

        bool reduced = false;
        while (rev_last_it != rev_first_it && !is_visible(*rev_last_it, m_settings)) {
            ++rev_last_it;
            reduced = true;
        }

        if (reduced && rev_last_it != m_vertices.rend())
            last_it = rev_last_it.base() - 1;

        if (travels_visible || wipes_visible) {
            // if the global range ends with a travel/wipe move, extend it to the travel/wipe end
            while (last_it != m_vertices.end() && last_it + 1 != m_vertices.end() &&
                   ((travels_visible && last_it->is_travel() && (last_it + 1)->is_travel()) ||
                    (wipes_visible && last_it->is_wipe() && (last_it + 1)->is_wipe()))) {
                  ++last_it;
            }
        }

        if (first_it != last_it)
            m_view_range.set_full(std::distance(m_vertices.begin(), first_it), std::distance(m_vertices.begin(), last_it));
        else
            m_view_range.set_full(Range());

        if (m_settings.top_layer_only_view_range) {
            const Interval& full_range = m_view_range.get_full();
            auto top_first_it = m_vertices.begin() + full_range[0];
            bool shortened = false;
            while (top_first_it != m_vertices.end() && (top_first_it->layer_id < layers_range[1] || !is_visible(*top_first_it, m_settings))) {
                ++top_first_it;
                shortened = true;
            }
            if (shortened)
                --top_first_it;

            // when spiral vase mode is enabled and only one layer is shown, extend the range by one step
            if (m_settings.spiral_vase_mode && layers_range[0] > 0 && layers_range[0] == layers_range[1])
                --top_first_it;
            m_view_range.set_enabled(std::distance(m_vertices.begin(), top_first_it), full_range[1]);
        }
        else
            m_view_range.set_enabled(m_view_range.get_full());
    }

    m_settings.update_view_full_range = false;
}

void ViewerImpl::update_color_ranges()
{
    // Color ranges do not need to be recalculated that often. If the following settings are the same
    // as last time, the current ranges are still valid. The recalculation is quite expensive.
    if (m_settings_used_for_ranges.has_value() &&
        m_settings.extrusion_roles_visibility == m_settings_used_for_ranges->extrusion_roles_visibility &&
        m_settings.options_visibility == m_settings_used_for_ranges->options_visibility)
        return;

    m_width_range.reset();
    m_height_range.reset();
    m_speed_range.reset();
    m_actual_speed_range.reset();
    m_fan_speed_range.reset();
    m_temperature_range.reset();
    // ORCA: Add Pressure Advance visualization support
    m_pressure_advance_range.reset();
    // ORCA: Add Acceleration visualization support
    m_acceleration_range.reset();
    // ORCA: Add Jerk visualization support
    m_jerk_range.reset();
    m_volumetric_rate_range.reset();
    m_actual_volumetric_rate_range.reset();
    m_layer_time_range[0].reset(); // ColorRange::EType::Linear
    m_layer_time_range[1].reset(); // ColorRange::EType::Logarithmic

    for (size_t i = 0; i < m_vertices.size(); i++) {
        const PathVertex& v = m_vertices[i];
        if (v.is_extrusion()) {
            m_height_range.update(round_to_bin(v.height));
            if (!v.is_custom_gcode() || m_settings.extrusion_roles_visibility[size_t(EGCodeExtrusionRole::Custom)]) {
                m_width_range.update(round_to_bin(v.width));
                m_volumetric_rate_range.update(round_to_bin(v.volumetric_rate()));
                m_actual_volumetric_rate_range.update(round_to_bin(v.actual_volumetric_rate()));
            }
            m_fan_speed_range.update(round_to_bin(v.fan_speed));
            m_temperature_range.update(round_to_bin(v.temperature));
            // ORCA: Add Pressure Advance visualization support
            if (v.pressure_advance >= 0.0f)
                m_pressure_advance_range.update(v.pressure_advance);
        }
        if ((v.is_travel() && m_settings.options_visibility[size_t(EOptionType::Travels)]) ||
            (v.is_wipe() && m_settings.options_visibility[size_t(EOptionType::Wipes)]) ||
             v.is_extrusion()) {
            m_speed_range.update(v.feedrate);
            m_actual_speed_range.update(v.actual_feedrate);
            // ORCA: Add Acceleration visualization support
            m_acceleration_range.update(v.acceleration);
            // ORCA: Add Jerk visualization support
            m_jerk_range.update(v.jerk);
        }
    }

    const std::vector<float> times = m_layers.get_times(m_settings.time_mode);
    for (size_t i = 0; i < m_layer_time_range.size(); ++i) {
        for (float t : times) {
            m_layer_time_range[i].update(t);
        }
    }

    m_settings_used_for_ranges = m_settings;
}

void ViewerImpl::update_heights_widths()
{
#ifdef ENABLE_OPENGL_ES
    std::vector<Vec3> heights_widths_angles;
    heights_widths_angles.reserve(m_vertices.size());
    extract_pos_and_or_hwa(m_vertices, m_travels_radius, m_wipes_radius, m_valid_lines_bitset, nullptr, &heights_widths_angles);
    m_texture_data.set_heights_widths_angles(heights_widths_angles);
#else
    if (m_heights_widths_angles_buf_id == 0)
        return;

    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, m_heights_widths_angles_buf_id));

    Vec3* buffer = static_cast<Vec3*>(glMapBuffer(GL_TEXTURE_BUFFER, GL_WRITE_ONLY));
    glcheck();

    for (size_t i = 0; i < m_vertices.size(); ++i) {
        const PathVertex& v = m_vertices[i];
        if (v.is_travel()) {
            buffer[i][0] = m_travels_radius;
            buffer[i][1] = m_travels_radius;
        }
        else if (v.is_wipe()) {
            buffer[i][0] = m_wipes_radius;
            buffer[i][1] = m_wipes_radius;
        }
    }

    glsafe(glUnmapBuffer(GL_TEXTURE_BUFFER));
    glsafe(glBindBuffer(GL_TEXTURE_BUFFER, 0));
#endif // ENABLE_OPENGL_ES
}

ProgressiveRenderResult ViewerImpl::render_segments(const Mat4x4& view_matrix, const Mat4x4& projection_matrix,
                                                    const Vec3& camera_position, size_t first_instance,
                                                    size_t max_instances)
{
    if (m_segments_shader_id == 0)
        return {};

#ifdef ENABLE_OPENGL_ES
    if (m_texture_data.get_enabled_segments_count() == 0)
#else
    if (m_enabled_segments_count == 0)
#endif // ENABLE_OPENGL_ES
        return {};

    const auto setup_begin = std::chrono::steady_clock::now();
    int curr_active_texture = 0;
    glsafe(glGetIntegerv(GL_ACTIVE_TEXTURE, &curr_active_texture));
    int curr_shader;
    glsafe(glGetIntegerv(GL_CURRENT_PROGRAM, &curr_shader));
    const bool curr_cull_face = glIsEnabled(GL_CULL_FACE);
    glcheck();

    glsafe(glUseProgram(m_segments_shader_id));

    const auto& er = m_settings.extrusion_render;

    glsafe(glUniform1i(m_uni_segments_positions_tex_id, 0));
    glsafe(glUniform1i(m_uni_segments_height_width_angle_tex_id, 1));
    glsafe(glUniform1i(m_uni_segments_colors_tex_id, 2));
    if (m_uni_segments_color_order_tex_id != -1)
        glsafe(glUniform1i(m_uni_segments_color_order_tex_id, 7));
    glsafe(glUniform1i(m_uni_segments_segment_index_tex_id, 3));
    if (m_uni_segments_chunk_desc_tex_id != -1)
        glsafe(glUniform1i(m_uni_segments_chunk_desc_tex_id, 4));
    glsafe(glUniformMatrix4fv(m_uni_segments_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
    glsafe(glUniformMatrix4fv(m_uni_segments_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));
    if (m_uni_segments_inverse_view_matrix_id != -1) {
        const Mat4x4 inverse_view_matrix = inverse(view_matrix);
        glsafe(glUniformMatrix4fv(m_uni_segments_inverse_view_matrix_id, 1, GL_FALSE, inverse_view_matrix.data()));
    }
    if (m_uni_segments_inverse_projection_matrix_id != -1) {
        const Mat4x4 inverse_projection_matrix = inverse(projection_matrix);
        glsafe(glUniformMatrix4fv(m_uni_segments_inverse_projection_matrix_id, 1, GL_FALSE, inverse_projection_matrix.data()));
    }
    glsafe(glUniform3fv(m_uni_segments_camera_position_id, 1, camera_position.data()));

    // Map UI quality slider (6..32) onto coarse raymarch steps; fragment shader
    // binary-searches the hit (5 iters) so mid slider values stay clean at grazing angles.
    const int ray_steps = std::clamp(er.raymarch_steps, 8, 40);
    glsafe(glUniform1f(m_uni_segments_cap_radius_scale_id, er.cap_radius_scale));
    glsafe(glUniform1i(m_uni_segments_cross_section_id, static_cast<int>(er.cross_section)));
    if (m_uni_segments_overlap_id != -1)
        glsafe(glUniform1i(m_uni_segments_overlap_id, static_cast<int>(er.overlap)));
    if (m_uni_segments_rect_chamfer_id != -1)
        glsafe(glUniform1f(m_uni_segments_rect_chamfer_id, er.rect_chamfer));
    glsafe(glUniform1f(m_uni_segments_ambient_id, er.ambient));
    glsafe(glUniform1f(m_uni_segments_diffuse_id, er.diffuse));
    glsafe(glUniform1f(m_uni_segments_specular_id, er.specular));
    glsafe(glUniform1f(m_uni_segments_shininess_id, er.shininess));
    if (m_uni_segments_backlight_id != -1)
        glsafe(glUniform1f(m_uni_segments_backlight_id, er.backlight));
    if (m_uni_segments_rim_id != -1)
        glsafe(glUniform1f(m_uni_segments_rim_id, er.rim));
    if (m_uni_segments_window_reflection_id != -1)
        glsafe(glUniform1f(m_uni_segments_window_reflection_id, er.window_reflection ? 1.0f : 0.0f));
    // Screen-space effects are composited by the app after the detailed pass,
    // using the completed raytraced color and depth. The former in-fragment
    // implementation sampled conservative proxy geometry and visibly leaked
    // its diamond silhouettes into reflections.
    if (m_uni_segments_screen_reflection_id != -1)
        glsafe(glUniform1f(m_uni_segments_screen_reflection_id, 0.0f));
    if (m_uni_segments_screen_reflection_strength_id != -1)
        glsafe(glUniform1f(m_uni_segments_screen_reflection_strength_id, er.screen_space_reflection_strength));
    if (m_uni_segments_screen_reflection_max_distance_id != -1)
        glsafe(glUniform1f(m_uni_segments_screen_reflection_max_distance_id, er.screen_space_reflection_max_distance_mm));
    if (m_uni_segments_screen_reflection_top_normal_min_id != -1)
        glsafe(glUniform1f(m_uni_segments_screen_reflection_top_normal_min_id, er.screen_space_reflection_top_normal_min));
    if (m_uni_segments_screen_reflection_min_height_id != -1)
        glsafe(glUniform1f(m_uni_segments_screen_reflection_min_height_id, er.screen_space_reflection_min_height_mm));
    if (m_uni_segments_screen_reflection_distance_falloff_power_id != -1)
        glsafe(glUniform1f(m_uni_segments_screen_reflection_distance_falloff_power_id, er.screen_space_reflection_distance_falloff_power));
    if (m_uni_segments_surface_grain_id != -1)
        glsafe(glUniform1f(m_uni_segments_surface_grain_id, er.surface_grain ? 1.0f : 0.0f));
    if (m_uni_segments_surface_grain_scale_id != -1)
        glsafe(glUniform1f(m_uni_segments_surface_grain_scale_id, er.surface_grain_scale_mm));
    if (m_uni_segments_surface_grain_strength_id != -1)
        glsafe(glUniform1f(m_uni_segments_surface_grain_strength_id, er.surface_grain_strength));
    if (m_uni_segments_weld_bead_ripples_id != -1)
        glsafe(glUniform1f(m_uni_segments_weld_bead_ripples_id, er.weld_bead_ripples ? 1.0f : 0.0f));
    if (m_uni_segments_lod_min_bead_px_id != -1)
        glsafe(glUniform1f(m_uni_segments_lod_min_bead_px_id, er.lod_min_bead_px));
    if (m_uni_segments_debug_chunk_tint_id != -1)
        glsafe(glUniform1f(m_uni_segments_debug_chunk_tint_id, er.debug_chunk_tint ? 1.0f : 0.0f));
    if (m_uni_segments_debug_highlight_chunk_start_id != -1)
        glsafe(glUniform1i(m_uni_segments_debug_highlight_chunk_start_id, m_debug_highlighted_chunk_start));
    if (m_uni_segments_individual_edge_sdf_id != -1)
        glsafe(glUniform1i(m_uni_segments_individual_edge_sdf_id, er.individual_edge_sdf ? 1 : 0));
    if (m_uni_segments_profile_mode_id != -1)
        glsafe(glUniform1i(m_uni_segments_profile_mode_id, m_fragment_profile_mode));
    // Desktop overrides this after choosing its proxy stream below. ES keeps
    // its legacy segment texture and therefore uses the user setting directly.
    if (m_uni_segments_tight_proxy_id != -1)
        glsafe(glUniform1i(m_uni_segments_tight_proxy_id, er.tight_proxy ? 1 : 0));
    if (m_uni_segments_px_per_mm_id != -1)
        glsafe(glUniform1f(m_uni_segments_px_per_mm_id, m_screen_px_per_mm));
    glsafe(glUniform3fv(m_uni_segments_fs_camera_position_id, 1, camera_position.data()));
    if (m_uni_segments_ray_steps_id != -1)
        glsafe(glUniform1i(m_uni_segments_ray_steps_id, ray_steps));

    // Raymarch AABBs through their front faces, making the rasterized fragment
    // correspond to the ray entry point. We intentionally do not promise
    // conservative depth: boundary rays can start inside the SDF and find
    // their visible surface before that entry point.
    GLint curr_cull_face_mode = GL_BACK;
    glsafe(glGetIntegerv(GL_CULL_FACE_MODE, &curr_cull_face_mode));
    glsafe(glEnable(GL_CULL_FACE));
    glsafe(glCullFace(GL_BACK));

#ifdef ENABLE_OPENGL_ES
    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));

    for (size_t i = 0; i < m_texture_data.get_count(); ++i) {
        const auto [id, count] = m_texture_data.get_enabled_segments_tex_id(i);
        if (count == 0)
            continue;
        glsafe(glActiveTexture(GL_TEXTURE0));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_texture_data.get_positions_tex_id(i).first));
        glsafe(glActiveTexture(GL_TEXTURE1));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_texture_data.get_heights_widths_angles_tex_id(i).first));
        glsafe(glActiveTexture(GL_TEXTURE2));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_texture_data.get_colors_tex_id(i).first));
        glsafe(glActiveTexture(GL_TEXTURE3));
        glsafe(glBindTexture(GL_TEXTURE_2D, id));
        m_segment_template.render(count);
    }
    const ProgressiveRenderResult result{ m_texture_data.get_enabled_segments_count(),
                                          m_texture_data.get_enabled_segments_count(), true };
#else
    std::array<int, 5> curr_bound_texture = { 0, 0, 0, 0, 0 };
    for (int i = 0; i < static_cast<int>(curr_bound_texture.size()); ++i) {
        glsafe(glActiveTexture(GL_TEXTURE0 + i));
        glsafe(glGetIntegerv(GL_TEXTURE_BINDING_BUFFER, &curr_bound_texture[i]));
    }

    glsafe(glActiveTexture(GL_TEXTURE0));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_positions_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, m_positions_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE1));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_heights_widths_angles_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, m_heights_widths_angles_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE2));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_colors_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_R32F, m_colors_buf_id));
    const bool use_skinny_chunk_sdf = er.skinny_chunk_sdf && !er.individual_edge_sdf;
    // Skinny chunks intentionally submit their parent descriptors directly:
    // one raymarched SDF proxy per strip, not one proxy per G1 edge.
    const bool use_tight_proxy = er.tight_proxy && !use_skinny_chunk_sdf && m_tight_proxy_count > 0;
    if (m_uni_segments_tight_proxy_id != -1)
        glsafe(glUniform1i(m_uni_segments_tight_proxy_id, use_tight_proxy ? 1 : 0));
    glsafe(glActiveTexture(GL_TEXTURE3));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, use_tight_proxy ? m_tight_proxy_tex_id : m_enabled_segments_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32UI, use_tight_proxy ? m_tight_proxy_buf_id : m_enabled_segments_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE4));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, use_tight_proxy ? m_tight_proxy_desc_tex_id : m_chunk_desc_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, use_tight_proxy ? m_tight_proxy_desc_buf_id : m_chunk_desc_buf_id));

    int curr_bound_tex7 = 0;
    glsafe(glActiveTexture(GL_TEXTURE7));
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_BUFFER, &curr_bound_tex7));
    if (er.overlap == EExtrusionOverlap::NewOnTop && m_color_order_tex_size != 0) {
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_color_order_tex_id));
        glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_R32F, m_color_order_buf_id));
    }

    // Depth-guard: chunks are sorted top-down (update_enabled_entities), so
    // draw them in fixed-size buckets, nearest-first. From the 2nd bucket on,
    // snapshot the depth buffer resolved by all earlier (nearer) buckets and
    // let the fragment shader discard fragments that cannot beat it before
    // paying for the raymarch (see NOTES.md "Performance"). Single-bucket
    // scenes (most of the test suite) take the exact same path as before,
    // with the guard uniform simply left off.
    int curr_bound_tex5 = 0;
    glsafe(glActiveTexture(GL_TEXTURE5));
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_tex5));
    int curr_bound_tex6 = 0;
    glsafe(glActiveTexture(GL_TEXTURE6));
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_tex6));
    int curr_bound_tex8 = 0;
    glsafe(glActiveTexture(GL_TEXTURE8));
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_tex8));

    GLint viewport[4] = { 0, 0, 0, 0 };
    glsafe(glGetIntegerv(GL_VIEWPORT, viewport));
    // The experiment deliberately gives ordinary GL depth one complete draw
    // of skinny parent chunks. It is the baseline for later conservative-vs-
    // lenient proxy rejection, so do not introduce bucket ordering here.
    const bool one_pass_skinny_chunks = use_skinny_chunk_sdf;
    const size_t bucket_count = one_pass_skinny_chunks ? (m_enabled_segments_count == 0 ? 0u : 1u) :
        (use_tight_proxy ? m_tight_proxy_bucket_offsets.size() - 1 :
        (m_enabled_segments_count + DEPTH_GUARD_BUCKET_SIZE - 1) / DEPTH_GUARD_BUCKET_SIZE);
    const size_t total_instances = use_tight_proxy ? m_tight_proxy_count : m_enabled_segments_count;
    const size_t requested_begin = std::min(first_instance, total_instances);
    const size_t requested_end = std::min(total_instances,
        max_instances > total_instances - requested_begin ? total_instances : requested_begin + max_instances);
    size_t rendered_end = requested_begin;
    const bool multi_bucket = bucket_count > 1;
    if (multi_bucket && (m_depth_guard_snapshot_tex_id == 0 ||
        m_depth_guard_snapshot_w != viewport[2] || m_depth_guard_snapshot_h != viewport[3])) {
        delete_textures(m_depth_guard_snapshot_tex_id);
        glsafe(glGenTextures(1, &m_depth_guard_snapshot_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_depth_guard_snapshot_tex_id));
        glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, viewport[2], viewport[3], 0,
            GL_DEPTH_COMPONENT, GL_FLOAT, nullptr));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE));
        m_depth_guard_snapshot_w = viewport[2];
        m_depth_guard_snapshot_h = viewport[3];
    }

    // Global conservative depth: draw one shrunken old-preview-style diamond
    // tube per edge, then copy its resolved depth. The core is a strict subset
    // of the detailed SDF beads, so it is safe both as initial scene depth and
    // as a guard texture. Keep debug proxy views untouched.
    const bool hide_raytraced = er.debug_hide_raytraced;
    const bool use_inner_core_depth_guard = !hide_raytraced &&
        (use_tight_proxy || use_skinny_chunk_sdf) &&
        m_tight_proxy_count > 0 && er.inner_core_depth_guard &&
        m_fragment_profile_mode == 0 && bucket_count > 0;
    const bool use_inner_core_depth = use_inner_core_depth_guard;
#ifndef ENABLE_OPENGL_ES
    size_t frame_profile_group_size = 1;
    // GL_ARB_timer_query is widely available on the 3.2 compatibility
    // contexts used by the application, even though GL_TIME_ELAPSED did not
    // become core until 3.3. GLAD resolves the 64-bit result entry point only
    // when that capability is present.
    if (m_frame_profiling_enabled && glad_glGetQueryObjectui64v != nullptr) {
        // A timer around every copy and draw perturbs the driver more than the
        // work being measured. Profile at most twelve contiguous depth ranges;
        // each range still contains the real snapshots and SDF draws in order.
        constexpr size_t MAX_PROFILE_GROUPS = 12;
        frame_profile_group_size = std::max<size_t>(1, (bucket_count + MAX_PROFILE_GROUPS - 1) / MAX_PROFILE_GROUPS);
        const size_t group_count = (bucket_count + frame_profile_group_size - 1) / frame_profile_group_size;
        const size_t query_count = (use_inner_core_depth ? 1 : 0) + group_count;
        m_frame_profile_queries.resize(query_count);
        if (query_count != 0)
            glsafe(glGenQueries(static_cast<GLsizei>(query_count), m_frame_profile_queries.data()));
        size_t query_index = 0;
        auto next_query = [&]() { return m_frame_profile_queries[query_index++]; };
        m_frame_profile_inner_core_query = use_inner_core_depth ? next_query() : 0;
        m_frame_profile_group_queries.resize(group_count);
        for (unsigned int& query : m_frame_profile_group_queries)
            query = next_query();
        assert(query_index == query_count);
        m_frame_profile_uses_gpu_timers = true;
    }
#endif // ENABLE_OPENGL_ES
    if (use_inner_core_depth && (m_inner_core_depth_snapshot_tex_id == 0 ||
        m_inner_core_depth_snapshot_w != viewport[2] || m_inner_core_depth_snapshot_h != viewport[3] ||
        (er.screen_space_reflection && m_inner_core_color_snapshot_tex_id == 0))) {
        delete_framebuffers(m_inner_core_depth_fbo_id);
        delete_textures(m_inner_core_depth_snapshot_tex_id);
        delete_textures(m_inner_core_color_snapshot_tex_id);
        glsafe(glGenTextures(1, &m_inner_core_depth_snapshot_tex_id));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_inner_core_depth_snapshot_tex_id));
        glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, viewport[2], viewport[3], 0,
            GL_DEPTH_COMPONENT, GL_FLOAT, nullptr));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE));
        glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE));
        if (er.screen_space_reflection) {
            glsafe(glGenTextures(1, &m_inner_core_color_snapshot_tex_id));
            glsafe(glBindTexture(GL_TEXTURE_2D, m_inner_core_color_snapshot_tex_id));
            glsafe(glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, viewport[2], viewport[3], 0,
                GL_RGBA, GL_UNSIGNED_BYTE, nullptr));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE));
            glsafe(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE));
        }
        m_inner_core_depth_snapshot_w = viewport[2];
        m_inner_core_depth_snapshot_h = viewport[3];

        // Its own FBO, isolated from the shared scene depth buffer: the
        // diamond is rendered with real depth test/write, but only into
        // this target, so an oversized diamond (see InnerCoreDepth_Vertex_
        // Shader) can never hard-reject a genuinely visible SDF fragment
        // via the ordinary GL depth test in the pass that follows -- it can
        // only feed the segments shader's own advisory known_depth check.
        glsafe(glGenFramebuffers(1, &m_inner_core_depth_fbo_id));
        GLint prev_fbo = 0;
        glsafe(glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prev_fbo));
        glsafe(glBindFramebuffer(GL_FRAMEBUFFER, m_inner_core_depth_fbo_id));
        glsafe(glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, m_inner_core_depth_snapshot_tex_id, 0));
        if (m_inner_core_color_snapshot_tex_id != 0) {
            glsafe(glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
                m_inner_core_color_snapshot_tex_id, 0));
            glsafe(glDrawBuffer(GL_COLOR_ATTACHMENT0));
        } else
            glsafe(glDrawBuffer(GL_NONE));
        glsafe(glReadBuffer(GL_NONE));
        assert(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
        glsafe(glBindFramebuffer(GL_FRAMEBUFFER, prev_fbo));
    }

    if (use_inner_core_depth) {
        std::array<GLboolean, 4> curr_color_mask = { GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE };
        glsafe(glGetBooleanv(GL_COLOR_WRITEMASK, curr_color_mask.data()));
        GLboolean curr_depth_mask = GL_TRUE;
        glsafe(glGetBooleanv(GL_DEPTH_WRITEMASK, &curr_depth_mask));
        const bool curr_depth_test = glIsEnabled(GL_DEPTH_TEST);
        const auto inner_core_begin = std::chrono::steady_clock::now();
#ifndef ENABLE_OPENGL_ES
        if (m_frame_profile_uses_gpu_timers)
            glsafe(glBeginQuery(GL_TIME_ELAPSED, m_frame_profile_inner_core_query));
#endif // ENABLE_OPENGL_ES

        GLint prev_draw_fbo = 0;
        GLint prev_read_fbo = 0;
        glsafe(glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prev_draw_fbo));
        glsafe(glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prev_read_fbo));
        glsafe(glBindFramebuffer(GL_FRAMEBUFFER, m_inner_core_depth_fbo_id));
        glsafe(glDrawBuffer(er.screen_space_reflection ? GL_COLOR_ATTACHMENT0 : GL_NONE));
        glsafe(glClear(GL_DEPTH_BUFFER_BIT | (er.screen_space_reflection ? GL_COLOR_BUFFER_BIT : 0)));
        glsafe(glEnable(GL_DEPTH_TEST));
        glsafe(glColorMask(er.screen_space_reflection, er.screen_space_reflection,
                           er.screen_space_reflection, er.screen_space_reflection));
        glsafe(glDepthMask(GL_TRUE));
        glsafe(glUseProgram(m_inner_core_depth_shader_id));
        glsafe(glUniform1i(m_uni_inner_core_depth_positions_tex_id, 0));
        glsafe(glUniform1i(m_uni_inner_core_depth_height_width_angle_tex_id, 1));
        glsafe(glUniform1i(m_uni_inner_core_depth_colors_tex_id, 2));
        glsafe(glUniform1i(m_uni_inner_core_depth_segment_index_tex_id, 3));
        glsafe(glUniform1i(m_uni_inner_core_depth_instance_offset_id, 0));
        glsafe(glUniformMatrix4fv(m_uni_inner_core_depth_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
        glsafe(glUniformMatrix4fv(m_uni_inner_core_depth_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));
        // The detail pass may be using skinny parent chunks, but the
        // conservative depth prepass always consumes its source-edge list.
        glsafe(glActiveTexture(GL_TEXTURE3));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_tight_proxy_tex_id));
        glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32UI, m_tight_proxy_buf_id));
        m_segment_template.render_diamond(m_tight_proxy_count);

        // NOTE: a tapered pyramid end-cap extension was attempted here and
        // reverted -- verified unsafe by --inner-core-depth-equivalence
        // (347 changed pixels). The taper is only proven safe against the
        // pill/chamfered-cylinder profiles along a single axis (pure lateral
        // or pure vertical offset); the combined case (both at once, i.e. a
        // general point on the pyramid's slanted face) can exceed the true
        // profile for flatter beads. Do not re-add without re-deriving the
        // general 2D bound, not just the two axis-aligned special cases.

        // Rendered directly into m_inner_core_depth_snapshot_tex_id via the
        // isolated FBO above -- no copy from the shared depth buffer needed
        // (and no risk of the oversized diamond hard-rejecting real SDF
        // fragments through the ordinary GL depth test in the pass that
        // follows; see the field comment on m_inner_core_depth_fbo_id).
        glsafe(glBindFramebuffer(GL_DRAW_FRAMEBUFFER, prev_draw_fbo));
        glsafe(glBindFramebuffer(GL_READ_FRAMEBUFFER, prev_read_fbo));
        glsafe(glActiveTexture(GL_TEXTURE6));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_inner_core_depth_snapshot_tex_id));
        if (er.screen_space_reflection) {
            glsafe(glActiveTexture(GL_TEXTURE8));
            glsafe(glBindTexture(GL_TEXTURE_2D, m_inner_core_color_snapshot_tex_id));
        }
        if (m_frame_profiling_enabled) {
#ifndef ENABLE_OPENGL_ES
            if (m_frame_profile_uses_gpu_timers)
                glsafe(glEndQuery(GL_TIME_ELAPSED));
            else
#endif // ENABLE_OPENGL_ES
            {
            glsafe(glFinish());
            m_last_frame_profile.inner_core_depth_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - inner_core_begin).count();
            }
        }

        glsafe(glDepthMask(curr_depth_mask));
        glsafe(glColorMask(curr_color_mask[0], curr_color_mask[1], curr_color_mask[2], curr_color_mask[3]));
        if (!curr_depth_test)
            glsafe(glDisable(GL_DEPTH_TEST));
        glsafe(glUseProgram(m_segments_shader_id));
        glsafe(glActiveTexture(GL_TEXTURE3));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, use_tight_proxy ? m_tight_proxy_tex_id : m_enabled_segments_tex_id));
        glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32UI,
                           use_tight_proxy ? m_tight_proxy_buf_id : m_enabled_segments_buf_id));
    }

    if (m_uni_segments_prev_depth_tex_id != -1)
        glsafe(glUniform1i(m_uni_segments_prev_depth_tex_id, 5));
    if (m_uni_segments_inner_core_depth_tex_id != -1)
        glsafe(glUniform1i(m_uni_segments_inner_core_depth_tex_id, 6));
    if (m_uni_segments_inner_core_color_tex_id != -1)
        glsafe(glUniform1i(m_uni_segments_inner_core_color_tex_id, 8));
    if (m_uni_segments_use_inner_core_depth_guard_id != -1)
        glsafe(glUniform1f(m_uni_segments_use_inner_core_depth_guard_id, use_inner_core_depth_guard ? 1.0f : 0.0f));
    if (m_uni_segments_viewport_origin_id != -1)
        glsafe(glUniform2i(m_uni_segments_viewport_origin_id, viewport[0], viewport[1]));

    if (m_frame_profiling_enabled) {
#ifndef ENABLE_OPENGL_ES
        if (!m_frame_profile_uses_gpu_timers)
            glsafe(glFinish());
#endif // ENABLE_OPENGL_ES
        const double total_setup_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - setup_begin).count();
        m_last_frame_profile.segment_setup_ms = std::max(0.0, total_setup_ms -
            m_last_frame_profile.inner_core_depth_ms);
        m_last_frame_profile.buckets.reserve(bucket_count);
#ifndef ENABLE_OPENGL_ES
        if (m_frame_profile_uses_gpu_timers) {
            const size_t group_count = m_frame_profile_group_queries.size();
            for (size_t group = 0; group < group_count; ++group) {
                const size_t first = group * frame_profile_group_size;
                m_last_frame_profile.buckets.push_back({ first, std::min(first + frame_profile_group_size, bucket_count), 0, 0.0, 0.0 });
            }
        }
#endif // ENABLE_OPENGL_ES
    }

    for (size_t bucket = 0; !hide_raytraced && bucket < bucket_count; ++bucket) {
        const size_t bucket_offset = one_pass_skinny_chunks ? 0u :
            (use_tight_proxy ? m_tight_proxy_bucket_offsets[bucket] : bucket * DEPTH_GUARD_BUCKET_SIZE);
        const size_t bucket_end = one_pass_skinny_chunks ? m_enabled_segments_count :
            (use_tight_proxy ? m_tight_proxy_bucket_offsets[bucket + 1] :
            std::min(bucket_offset + DEPTH_GUARD_BUCKET_SIZE, m_enabled_segments_count));
        const size_t offset = std::max(bucket_offset, requested_begin);
        const size_t end = std::min(bucket_end, requested_end);
        if (end <= offset)
            continue;
        const size_t count = end - offset;
        const bool use_guard = bucket > 0;
#ifndef ENABLE_OPENGL_ES
        const size_t profile_group = bucket / frame_profile_group_size;
        if (m_frame_profile_uses_gpu_timers && bucket % frame_profile_group_size == 0)
            glsafe(glBeginQuery(GL_TIME_ELAPSED, m_frame_profile_group_queries[profile_group]));
#endif // ENABLE_OPENGL_ES
        double depth_snapshot_ms = 0.0;
        if (use_guard) {
            const auto copy_begin = std::chrono::steady_clock::now();
            glsafe(glActiveTexture(GL_TEXTURE5));
            glsafe(glBindTexture(GL_TEXTURE_2D, m_depth_guard_snapshot_tex_id));
            glsafe(glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, viewport[0], viewport[1], viewport[2], viewport[3]));
            if (m_frame_profiling_enabled) {
#ifndef ENABLE_OPENGL_ES
                if (!m_frame_profile_uses_gpu_timers)
#endif // ENABLE_OPENGL_ES
                {
                glsafe(glFinish());
                depth_snapshot_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - copy_begin).count();
                m_last_frame_profile.depth_snapshot_ms += depth_snapshot_ms;
                }
            }
        }
        if (m_uni_segments_use_depth_guard_id != -1)
            glsafe(glUniform1f(m_uni_segments_use_depth_guard_id, use_guard ? 1.0f : 0.0f));
        if (m_uni_segments_instance_offset_id != -1)
            glsafe(glUniform1i(m_uni_segments_instance_offset_id, static_cast<int>(offset)));
        const auto draw_begin = std::chrono::steady_clock::now();
        m_segment_template.render(count);
        if (m_frame_profiling_enabled) {
#ifndef ENABLE_OPENGL_ES
            if (!m_frame_profile_uses_gpu_timers)
#endif // ENABLE_OPENGL_ES
            {
            glsafe(glFinish());
            const double draw_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - draw_begin).count();
            if (bucket == 0)
                m_last_frame_profile.nearest_bucket_ms += draw_ms;
            else
                m_last_frame_profile.guarded_buckets_ms += draw_ms;
            m_last_frame_profile.buckets.push_back({ bucket, bucket + 1, count, depth_snapshot_ms, draw_ms });
            }
#ifndef ENABLE_OPENGL_ES
            if (m_frame_profile_uses_gpu_timers)
                m_last_frame_profile.buckets[profile_group].instance_count += count;
            if (m_frame_profile_uses_gpu_timers &&
                (bucket + 1 == bucket_count || (bucket + 1) % frame_profile_group_size == 0))
                glsafe(glEndQuery(GL_TIME_ELAPSED));
#endif // ENABLE_OPENGL_ES
            ++m_last_frame_profile.bucket_count;
        }
        rendered_end = end;
    }
    if (hide_raytraced)
        rendered_end = total_instances;

    const ProgressiveRenderResult result{ rendered_end, total_instances, rendered_end >= total_instances };
    if (result.complete)
        render_proxy_wireframe_overlays(view_matrix, projection_matrix, camera_position, use_tight_proxy);
#endif // ENABLE_OPENGL_ES

    glsafe(glCullFace(curr_cull_face_mode));
    if (!curr_cull_face)
        glsafe(glDisable(GL_CULL_FACE));

    glsafe(glUseProgram(curr_shader));
#ifndef ENABLE_OPENGL_ES
    glsafe(glActiveTexture(GL_TEXTURE5));
    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_tex5));
    glsafe(glActiveTexture(GL_TEXTURE6));
    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_tex6));
    glsafe(glActiveTexture(GL_TEXTURE7));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, curr_bound_tex7));
    glsafe(glActiveTexture(GL_TEXTURE8));
    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_tex8));
    for (int i = 0; i < static_cast<int>(curr_bound_texture.size()); ++i) {
        glsafe(glActiveTexture(GL_TEXTURE0 + i));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, curr_bound_texture[i]));
    }
#else
    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
#endif // ENABLE_OPENGL_ES
    glsafe(glActiveTexture(curr_active_texture));
    return result;
}

#ifndef ENABLE_OPENGL_ES
void ViewerImpl::render_proxy_wireframe_overlays(const Mat4x4& view_matrix, const Mat4x4& projection_matrix,
                                                 const Vec3& camera_position, bool use_tight_proxy)
{
    const auto& er = m_settings.extrusion_render;
    if (!er.debug_wireframe_conservative && !er.debug_wireframe_bounding && !er.debug_wireframe_vanilla)
        return;

    GLboolean curr_depth_mask = GL_TRUE;
    glsafe(glGetBooleanv(GL_DEPTH_WRITEMASK, &curr_depth_mask));
    const bool curr_depth_test = glIsEnabled(GL_DEPTH_TEST);
    const bool curr_cull_face = glIsEnabled(GL_CULL_FACE);
    GLint curr_polygon_mode[2] = { GL_FILL, GL_FILL };
    glsafe(glGetIntegerv(GL_POLYGON_MODE, curr_polygon_mode));

    // Conserv/vanilla diamonds live inside the SDF bead; depth testing would
    // hide them entirely. Draw all proxy wireframes on top so they read.
    glsafe(glDisable(GL_DEPTH_TEST));
    glsafe(glDepthMask(GL_FALSE));
    glsafe(glDisable(GL_CULL_FACE));
    glsafe(glPolygonMode(GL_FRONT_AND_BACK, GL_LINE));
    glsafe(glLineWidth(1.5f));

    // Positions / HWA / colours are already bound on units 0-2 from the SDF pass.
    // Rebind the instance streams per overlay so each path sees the right list.

    if (er.debug_wireframe_conservative && m_wireframe_conservative_shader_id != 0 && m_tight_proxy_count > 0) {
        glsafe(glUseProgram(m_wireframe_conservative_shader_id));
        glsafe(glUniformMatrix4fv(m_uni_wf_conserv_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
        glsafe(glUniformMatrix4fv(m_uni_wf_conserv_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));
        glsafe(glUniform1i(m_uni_wf_conserv_positions_tex_id, 0));
        glsafe(glUniform1i(m_uni_wf_conserv_height_width_angle_tex_id, 1));
        glsafe(glUniform1i(m_uni_wf_conserv_segment_index_tex_id, 3));
        glsafe(glUniform1i(m_uni_wf_conserv_instance_offset_id, 0));
        // Magenta: inner-core depth diamonds.
        glsafe(glUniform3f(m_uni_wf_conserv_color_id, 1.0f, 0.2f, 0.85f));
        glsafe(glActiveTexture(GL_TEXTURE3));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_tight_proxy_tex_id));
        glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32UI, m_tight_proxy_buf_id));
        m_segment_template.render_diamond(m_tight_proxy_count);
    }

    if (er.debug_wireframe_bounding && m_wireframe_bounding_shader_id != 0) {
        const size_t count = use_tight_proxy ? m_tight_proxy_count : m_enabled_segments_count;
        if (count > 0) {
            glsafe(glUseProgram(m_wireframe_bounding_shader_id));
            glsafe(glUniformMatrix4fv(m_uni_wf_bound_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
            glsafe(glUniformMatrix4fv(m_uni_wf_bound_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));
            glsafe(glUniform3fv(m_uni_wf_bound_camera_position_id, 1, camera_position.data()));
            glsafe(glUniform1i(m_uni_wf_bound_positions_tex_id, 0));
            glsafe(glUniform1i(m_uni_wf_bound_height_width_angle_tex_id, 1));
            glsafe(glUniform1i(m_uni_wf_bound_colors_tex_id, 2));
            if (m_uni_wf_bound_color_order_tex_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_color_order_tex_id, 7));
            glsafe(glUniform1i(m_uni_wf_bound_segment_index_tex_id, 3));
            if (m_uni_wf_bound_chunk_desc_tex_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_chunk_desc_tex_id, 4));
            if (m_uni_wf_bound_cross_section_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_cross_section_id, static_cast<int>(er.cross_section)));
            if (m_uni_wf_bound_overlap_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_overlap_id, static_cast<int>(er.overlap)));
            if (m_uni_wf_bound_tight_proxy_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_tight_proxy_id, use_tight_proxy ? 1 : 0));
            if (m_uni_wf_bound_individual_edge_sdf_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_individual_edge_sdf_id, er.individual_edge_sdf ? 1 : 0));
            if (m_uni_wf_bound_debug_highlight_chunk_start_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_debug_highlight_chunk_start_id, -1));
            if (m_uni_wf_bound_instance_offset_id != -1)
                glsafe(glUniform1i(m_uni_wf_bound_instance_offset_id, 0));
            // Cyan: SDF rasterization boxes (tight / skinny / AABB).
            glsafe(glUniform3f(m_uni_wf_bound_color_id, 0.15f, 0.95f, 1.0f));
            glsafe(glActiveTexture(GL_TEXTURE3));
            glsafe(glBindTexture(GL_TEXTURE_BUFFER, use_tight_proxy ? m_tight_proxy_tex_id : m_enabled_segments_tex_id));
            glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32UI,
                               use_tight_proxy ? m_tight_proxy_buf_id : m_enabled_segments_buf_id));
            glsafe(glActiveTexture(GL_TEXTURE4));
            glsafe(glBindTexture(GL_TEXTURE_BUFFER, use_tight_proxy ? m_tight_proxy_desc_tex_id : m_chunk_desc_tex_id));
            glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F,
                               use_tight_proxy ? m_tight_proxy_desc_buf_id : m_chunk_desc_buf_id));
            m_segment_template.render(count);
        }
    }

    if (er.debug_wireframe_vanilla && m_wireframe_vanilla_shader_id != 0 && m_tight_proxy_count > 0) {
        glsafe(glUseProgram(m_wireframe_vanilla_shader_id));
        glsafe(glUniformMatrix4fv(m_uni_wf_vanilla_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
        glsafe(glUniformMatrix4fv(m_uni_wf_vanilla_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));
        glsafe(glUniform1i(m_uni_wf_vanilla_positions_tex_id, 0));
        glsafe(glUniform1i(m_uni_wf_vanilla_height_width_angle_tex_id, 1));
        glsafe(glUniform1i(m_uni_wf_vanilla_color_tex_id, 2));
        glsafe(glUniform1i(m_uni_wf_vanilla_segment_index_tex_id, 3));
        glsafe(glUniform1i(m_uni_wf_vanilla_instance_offset_id, 0));
        // Yellow: 0.35× fast-preview diamonds.
        glsafe(glUniform3f(m_uni_wf_vanilla_color_id, 1.0f, 0.9f, 0.15f));
        glsafe(glActiveTexture(GL_TEXTURE3));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_tight_proxy_tex_id));
        glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32UI, m_tight_proxy_buf_id));
        m_segment_template.render_diamond(m_tight_proxy_count);
    }

    glsafe(glPolygonMode(GL_FRONT_AND_BACK, curr_polygon_mode[0]));
    glsafe(glDepthMask(curr_depth_mask));
    if (curr_cull_face)
        glsafe(glEnable(GL_CULL_FACE));
    else
        glsafe(glDisable(GL_CULL_FACE));
    if (!curr_depth_test)
        glsafe(glDisable(GL_DEPTH_TEST));
}

void ViewerImpl::render_segments_fast_preview(const Mat4x4& view_matrix, const Mat4x4& projection_matrix,
                                               const Vec3& camera_position)
#else
void ViewerImpl::render_segments_fast_preview(const Mat4x4&, const Mat4x4&, const Vec3&)
#endif
{
#ifndef ENABLE_OPENGL_ES
    // Fast preview intentionally uses the complete vanilla edge stream. The
    // tight-proxy stream is an SDF optimization and is sparse by design; using
    // it here drops most visible lines (roughly 1-in-10 on dense scenes).
    if (m_vanilla_tube_shader_id == 0 || m_vanilla_segments_count == 0)
        return;

    int curr_active_texture = 0;
    glsafe(glGetIntegerv(GL_ACTIVE_TEXTURE, &curr_active_texture));
    int curr_shader = 0;
    glsafe(glGetIntegerv(GL_CURRENT_PROGRAM, &curr_shader));
    const bool curr_depth_test = glIsEnabled(GL_DEPTH_TEST);
    const bool curr_cull_face = glIsEnabled(GL_CULL_FACE);
    // The camera-facing billboard flip (horizontal_vertical_view_signs_array
    // in the vertex shader) deliberately reorients each instance's winding
    // per frame to keep the right silhouette from any angle, so it is not
    // consistently front- or back-facing. Face culling must stay off here,
    // same as the original pre-raymarch renderer did around this same draw.
    glsafe(glDisable(GL_CULL_FACE));

    glsafe(glUseProgram(m_vanilla_tube_shader_id));
    glsafe(glUniformMatrix4fv(m_uni_vanilla_tube_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
    glsafe(glUniformMatrix4fv(m_uni_vanilla_tube_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));
    glsafe(glUniform3fv(m_uni_vanilla_tube_camera_position_id, 1, camera_position.data()));
    glsafe(glUniform1i(m_uni_vanilla_tube_positions_tex_id, 0));
    glsafe(glUniform1i(m_uni_vanilla_tube_height_width_angle_tex_id, 1));
    glsafe(glUniform1i(m_uni_vanilla_tube_color_tex_id, 2));
    glsafe(glUniform1f(m_uni_vanilla_tube_fast_ambient_id, m_settings.extrusion_render.fast_ambient));
    glsafe(glUniform1f(m_uni_vanilla_tube_fast_diffuse_id, m_settings.extrusion_render.fast_diffuse));
    glsafe(glUniform1f(m_uni_vanilla_tube_fast_specular_id, m_settings.extrusion_render.fast_specular));
    glsafe(glUniform1f(m_uni_vanilla_tube_fast_shininess_id, m_settings.extrusion_render.fast_shininess));
    glsafe(glUniform1i(m_uni_vanilla_tube_segment_index_tex_id, 3));

    std::array<int, 4> curr_bound_texture = { 0, 0, 0, 0 };
    for (int i = 0; i < static_cast<int>(curr_bound_texture.size()); ++i) {
        glsafe(glActiveTexture(GL_TEXTURE0 + i));
        glsafe(glGetIntegerv(GL_TEXTURE_BINDING_BUFFER, &curr_bound_texture[i]));
    }

    glsafe(glActiveTexture(GL_TEXTURE0));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_positions_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, m_positions_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE1));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_heights_widths_angles_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, m_heights_widths_angles_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE2));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_colors_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_R32F, m_colors_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE3));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_vanilla_segments_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_R32UI, m_vanilla_segments_buf_id));

    glsafe(glEnable(GL_DEPTH_TEST));
    m_segment_template.render_vanilla_tube(m_vanilla_segments_count);
    if (!curr_depth_test)
        glsafe(glDisable(GL_DEPTH_TEST));
    if (curr_cull_face)
        glsafe(glEnable(GL_CULL_FACE));

    for (int i = 0; i < static_cast<int>(curr_bound_texture.size()); ++i) {
        glsafe(glActiveTexture(GL_TEXTURE0 + i));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, curr_bound_texture[i]));
    }
    glsafe(glUseProgram(curr_shader));
    glsafe(glActiveTexture(curr_active_texture));
#endif // ENABLE_OPENGL_ES
}

void ViewerImpl::render_options(const Mat4x4& view_matrix, const Mat4x4& projection_matrix)
{
    if (m_options_shader_id == 0)
        return;

#ifdef ENABLE_OPENGL_ES
    const size_t options_count = m_texture_data.get_enabled_options_count();
#else
    const size_t options_count = m_enabled_options_count;
#endif // ENABLE_OPENGL_ES
    if (options_count == 0)
        return;

    int curr_active_texture = 0;
    glsafe(glGetIntegerv(GL_ACTIVE_TEXTURE, &curr_active_texture));
    int curr_shader;
    glsafe(glGetIntegerv(GL_CURRENT_PROGRAM, &curr_shader));
    const bool curr_cull_face = glIsEnabled(GL_CULL_FACE);
    GLint curr_cull_face_mode = GL_BACK;
    glsafe(glGetIntegerv(GL_CULL_FACE_MODE, &curr_cull_face_mode));
    glcheck();

    glsafe(glUseProgram(m_options_shader_id));

    glsafe(glUniform1i(m_uni_options_positions_tex_id, 0));
    glsafe(glUniform1i(m_uni_options_height_width_angle_tex_id, 1));
    glsafe(glUniform1i(m_uni_options_colors_tex_id, 2));
    glsafe(glUniform1i(m_uni_options_segment_index_tex_id, 3));
    glsafe(glUniform1i(m_uni_options_marker_absolute_mm_id, 1));
    glsafe(glUniform1f(m_uni_options_marker_size_factor_id, m_settings.retract_marker.size_factor));
    glsafe(glUniform1f(m_uni_options_surface_grain_id, m_settings.extrusion_render.surface_grain ? 1.0f : 0.0f));
    glsafe(glUniform1f(m_uni_options_surface_grain_scale_id, m_settings.extrusion_render.surface_grain_scale_mm));
    glsafe(glUniform1f(m_uni_options_surface_grain_strength_id, m_settings.extrusion_render.surface_grain_strength));
    const auto& er = m_settings.extrusion_render;
    if (m_uni_options_ambient_id != -1)
        glsafe(glUniform1f(m_uni_options_ambient_id, er.ambient));
    if (m_uni_options_diffuse_id != -1)
        glsafe(glUniform1f(m_uni_options_diffuse_id, er.diffuse));
    if (m_uni_options_specular_id != -1)
        glsafe(glUniform1f(m_uni_options_specular_id, er.specular));
    if (m_uni_options_shininess_id != -1)
        glsafe(glUniform1f(m_uni_options_shininess_id, er.shininess));
    if (m_uni_options_backlight_id != -1)
        glsafe(glUniform1f(m_uni_options_backlight_id, er.backlight));
    if (m_uni_options_rim_id != -1)
        glsafe(glUniform1f(m_uni_options_rim_id, er.rim));
    if (m_uni_options_window_reflection_id != -1)
        glsafe(glUniform1f(m_uni_options_window_reflection_id, er.window_reflection ? 1.0f : 0.0f));
    glsafe(glUniformMatrix4fv(m_uni_options_view_matrix_id, 1, GL_FALSE, view_matrix.data()));
    glsafe(glUniformMatrix4fv(m_uni_options_projection_matrix_id, 1, GL_FALSE, projection_matrix.data()));

    glsafe(glEnable(GL_CULL_FACE));
    // RetractOptionTemplate is authored counter-clockwise when viewed from
    // outside. Do not inherit a front-culling mode from a previous draw.
    glsafe(glCullFace(GL_BACK));

#ifdef ENABLE_OPENGL_ES
    int curr_bound_texture = 0;
    glsafe(glGetIntegerv(GL_TEXTURE_BINDING_2D, &curr_bound_texture));

    for (size_t i = 0; i < m_texture_data.get_count(); ++i) {
        const auto [id, count] = m_texture_data.get_enabled_options_tex_id(i);
        if (count == 0)
            continue;
        glsafe(glActiveTexture(GL_TEXTURE0));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_texture_data.get_positions_tex_id(i).first));
        glsafe(glActiveTexture(GL_TEXTURE1));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_texture_data.get_heights_widths_angles_tex_id(i).first));
        glsafe(glActiveTexture(GL_TEXTURE2));
        glsafe(glBindTexture(GL_TEXTURE_2D, m_texture_data.get_colors_tex_id(i).first));
        glsafe(glActiveTexture(GL_TEXTURE3));
        glsafe(glBindTexture(GL_TEXTURE_2D, id));
        m_retract_option_template.render(m_settings.retract_marker.style, count);
    }
#else
    std::array<int, 4> curr_bound_texture = { 0, 0, 0, 0 };
    for (int i = 0; i < curr_bound_texture.size(); ++i) {
        glsafe(glActiveTexture(GL_TEXTURE0 + i));
        glsafe(glGetIntegerv(GL_TEXTURE_BINDING_BUFFER, &curr_bound_texture[i]));
    }

    glsafe(glActiveTexture(GL_TEXTURE0));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_positions_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, m_positions_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE1));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_heights_widths_angles_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, m_heights_widths_angles_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE2));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_colors_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_R32F, m_colors_buf_id));
    glsafe(glActiveTexture(GL_TEXTURE3));
    glsafe(glBindTexture(GL_TEXTURE_BUFFER, m_enabled_options_tex_id));
    glsafe(glTexBuffer(GL_TEXTURE_BUFFER, GL_R32UI, m_enabled_options_buf_id));

    m_retract_option_template.render(m_settings.retract_marker.style, m_enabled_options_count);
#endif // ENABLE_OPENGL_ES

    glsafe(glCullFace(curr_cull_face_mode));
    if (!curr_cull_face)
        glsafe(glDisable(GL_CULL_FACE));

    glsafe(glUseProgram(curr_shader));
#ifdef ENABLE_OPENGL_ES
    glsafe(glBindTexture(GL_TEXTURE_2D, curr_bound_texture));
#else
    for (int i = 0; i < curr_bound_texture.size(); ++i) {
        glsafe(glActiveTexture(GL_TEXTURE0 + i));
        glsafe(glBindTexture(GL_TEXTURE_BUFFER, curr_bound_texture[i]));
    }
#endif // ENABLE_OPENGL_ES
    glsafe(glActiveTexture(curr_active_texture));
}

#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
void ViewerImpl::render_cog_marker(const Mat4x4& view_matrix, const Mat4x4& projection_matrix)
{
    if (m_cog_marker_shader_id == 0)
        return;

    int curr_shader;
    glsafe(glGetIntegerv(GL_CURRENT_PROGRAM, &curr_shader));
    const bool curr_cull_face = glIsEnabled(GL_CULL_FACE);
    const bool curr_depth_test = glIsEnabled(GL_DEPTH_TEST);
    glcheck();

    glsafe(glEnable(GL_CULL_FACE));
    glsafe(glDisable(GL_DEPTH_TEST));

    glsafe(glUseProgram(m_cog_marker_shader_id));

    glsafe(glUniform3fv(m_uni_cog_marker_world_center_position, 1, m_cog_marker.get_position().data()));
    glsafe(glUniform1f(m_uni_cog_marker_scale_factor, m_cog_marker_scale_factor));
    glsafe(glUniformMatrix4fv(m_uni_cog_marker_view_matrix, 1, GL_FALSE, view_matrix.data()));
    glsafe(glUniformMatrix4fv(m_uni_cog_marker_projection_matrix, 1, GL_FALSE, projection_matrix.data()));

    m_cog_marker.render();

    if (curr_depth_test)
        glsafe(glEnable(GL_DEPTH_TEST));
    if (!curr_cull_face)
        glsafe(glDisable(GL_CULL_FACE));

    glsafe(glUseProgram(curr_shader));
}

void ViewerImpl::render_tool_marker(const Mat4x4& view_matrix, const Mat4x4& projection_matrix)
{
    if (m_tool_marker_shader_id == 0)
        return;

    if (m_view_range.get_visible()[1] == m_view_range.get_enabled()[1])
        return;

    m_tool_marker.set_position(get_current_vertex().position);

    int curr_shader;
    glsafe(glGetIntegerv(GL_CURRENT_PROGRAM, &curr_shader));
    const bool curr_cull_face = glIsEnabled(GL_CULL_FACE);
    GLboolean curr_depth_mask;
    glsafe(glGetBooleanv(GL_DEPTH_WRITEMASK, &curr_depth_mask));
    const bool curr_blend = glIsEnabled(GL_BLEND);
    glcheck();
    int curr_blend_func;
    glsafe(glGetIntegerv(GL_BLEND_SRC_ALPHA, &curr_blend_func));

    glsafe(glDisable(GL_CULL_FACE));
    glsafe(glDepthMask(GL_FALSE));
    glsafe(glEnable(GL_BLEND));
    glsafe(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));

    glsafe(glUseProgram(m_tool_marker_shader_id));

    const Vec3& origin = m_tool_marker.get_position();
    const Vec3 offset = { 0.0f, 0.0f, m_tool_marker.get_offset_z() };
    const Vec3 position = origin + offset;
    glsafe(glUniform3fv(m_uni_tool_marker_world_origin, 1, position.data()));
    glsafe(glUniform1f(m_uni_tool_marker_scale_factor, m_tool_marker_scale_factor));
    glsafe(glUniformMatrix4fv(m_uni_tool_marker_view_matrix, 1, GL_FALSE, view_matrix.data()));
    glsafe(glUniformMatrix4fv(m_uni_tool_marker_projection_matrix, 1, GL_FALSE, projection_matrix.data()));
    const Color& color = m_tool_marker.get_color();
    glsafe(glUniform4f(m_uni_tool_marker_color_base, color[0], color[1], color[2], m_tool_marker.get_alpha()));

    m_tool_marker.render();

    glsafe(glBlendFunc(GL_SRC_ALPHA, curr_blend_func));
    if (!curr_blend)
        glsafe(glDisable(GL_BLEND));
    if (curr_depth_mask == GL_TRUE)
        glsafe(glDepthMask(GL_TRUE));
    if (curr_cull_face)
        glsafe(glEnable(GL_CULL_FACE));

    glsafe(glUseProgram(curr_shader));
}
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

} // namespace libvgcode
