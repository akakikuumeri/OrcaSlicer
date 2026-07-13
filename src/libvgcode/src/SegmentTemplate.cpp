///|/ Copyright (c) Prusa Research 2023 Enrico Turri @enricoturri1966, Pavel Mikuš @Godrak
///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#include "SegmentTemplate.hpp"
#include "OpenGLUtils.hpp"

#include <cstdint>
#include <vector>

namespace libvgcode {

namespace {

// Unit cube [-0.5, 0.5]^3 as triangle list (36 vertices).
std::vector<float> build_unit_cube()
{
    // 6 faces × 2 tris × 3 verts × 3 floats
    static const float kCorners[8][3] = {
        { -0.5f, -0.5f, -0.5f },
        {  0.5f, -0.5f, -0.5f },
        {  0.5f,  0.5f, -0.5f },
        { -0.5f,  0.5f, -0.5f },
        { -0.5f, -0.5f,  0.5f },
        {  0.5f, -0.5f,  0.5f },
        {  0.5f,  0.5f,  0.5f },
        { -0.5f,  0.5f,  0.5f },
    };
    // Winding so outward faces are CCW when viewed from outside.
    static const int kFaces[6][4] = {
        { 0, 1, 2, 3 }, // -Z
        { 4, 7, 6, 5 }, // +Z
        { 0, 4, 5, 1 }, // -Y
        { 3, 2, 6, 7 }, // +Y
        { 0, 3, 7, 4 }, // -X
        { 1, 5, 6, 2 }, // +X
    };

    std::vector<float> data;
    data.reserve(36 * 3);
    auto push = [&](int idx) {
        data.push_back(kCorners[idx][0]);
        data.push_back(kCorners[idx][1]);
        data.push_back(kCorners[idx][2]);
    };
    for (const auto& face : kFaces) {
        push(face[0]); push(face[1]); push(face[2]);
        push(face[0]); push(face[2]); push(face[3]);
    }
    return data;
}

// Open diamond prism along X. The core-depth vertex shader scales Y/Z by a
// deliberately shrunken extrusion half-width/half-height. Omitting end caps
// keeps the proxy inside the detailed bead even at free line ends.
std::vector<float> build_unit_diamond_prism()
{
    static const float kCorners[8][3] = {
        { -0.5f,  0.0f,  0.5f }, // 0: start/top
        { -0.5f,  0.5f,  0.0f }, // 1: start/right
        { -0.5f,  0.0f, -0.5f }, // 2: start/bottom
        { -0.5f, -0.5f,  0.0f }, // 3: start/left
        {  0.5f,  0.0f,  0.5f }, // 4: end/top
        {  0.5f,  0.5f,  0.0f }, // 5: end/right
        {  0.5f,  0.0f, -0.5f }, // 6: end/bottom
        {  0.5f, -0.5f,  0.0f }, // 7: end/left
    };
    static const int kFaces[4][4] = {
        { 0, 4, 5, 1 }, // top/right
        { 1, 5, 6, 2 }, // bottom/right
        { 2, 6, 7, 3 }, // bottom/left
        { 3, 7, 4, 0 }, // top/left
    };

    std::vector<float> data;
    data.reserve(24 * 3);
    auto push = [&](int idx) {
        data.push_back(kCorners[idx][0]);
        data.push_back(kCorners[idx][1]);
        data.push_back(kCorners[idx][2]);
    };
    for (const auto& face : kFaces) {
        push(face[0]); push(face[1]); push(face[2]);
        push(face[0]); push(face[2]); push(face[3]);
    }
    return data;
}

// Instanced "spike" prism ported from the pre-raymarch libvgcode renderer.
// Each of the 24 array elements IS a vertex_id (0-7); the vertex shader
// expands it into the real bead cross-section, so there is no positional
// data here at all -- just which of the 8 logical corners this draw-call
// vertex corresponds to.
//|     /1-------6\     |
//|    / |       | \    |
//|   2--0-------5--7   |
//|    \ |       | /    |
//|      3-------4      |
std::vector<uint8_t> build_vanilla_tube_vertex_ids()
{
    return {
        0, 1, 2, // front spike
        0, 2, 3, // front spike
        0, 3, 4, // right/bottom body
        0, 4, 5, // right/bottom body
        0, 5, 6, // left/top body
        0, 6, 1, // left/top body
        5, 4, 7, // back spike
        5, 7, 6, // back spike
    };
}

} // namespace

void SegmentTemplate::init()
{
    if (m_vao_id != 0)
        return;

    const std::vector<float> vertex_data = build_unit_cube();
    m_vertex_count = static_cast<int>(vertex_data.size() / 3);
    m_size_in_bytes_gpu = vertex_data.size() * sizeof(float);

    int curr_vertex_array;
    glsafe(glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &curr_vertex_array));
    int curr_array_buffer;
    glsafe(glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &curr_array_buffer));

    glsafe(glGenVertexArrays(1, &m_vao_id));
    glsafe(glBindVertexArray(m_vao_id));

    glsafe(glGenBuffers(1, &m_vbo_id));
    glsafe(glBindBuffer(GL_ARRAY_BUFFER, m_vbo_id));
    glsafe(glBufferData(GL_ARRAY_BUFFER, vertex_data.size() * sizeof(float), vertex_data.data(), GL_STATIC_DRAW));
    glsafe(glEnableVertexAttribArray(0));
    glsafe(glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, (const void*)0));

    glsafe(glBindBuffer(GL_ARRAY_BUFFER, curr_array_buffer));
    glsafe(glBindVertexArray(curr_vertex_array));

    const std::vector<float> diamond_data = build_unit_diamond_prism();
    m_diamond_vertex_count = static_cast<int>(diamond_data.size() / 3);
    m_size_in_bytes_gpu += diamond_data.size() * sizeof(float);

    glsafe(glGenVertexArrays(1, &m_diamond_vao_id));
    glsafe(glBindVertexArray(m_diamond_vao_id));
    glsafe(glGenBuffers(1, &m_diamond_vbo_id));
    glsafe(glBindBuffer(GL_ARRAY_BUFFER, m_diamond_vbo_id));
    glsafe(glBufferData(GL_ARRAY_BUFFER, diamond_data.size() * sizeof(float), diamond_data.data(), GL_STATIC_DRAW));
    glsafe(glEnableVertexAttribArray(0));
    glsafe(glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, (const void*)0));

    glsafe(glBindBuffer(GL_ARRAY_BUFFER, curr_array_buffer));
    glsafe(glBindVertexArray(curr_vertex_array));

    glsafe(glBindBuffer(GL_ARRAY_BUFFER, curr_array_buffer));
    glsafe(glBindVertexArray(curr_vertex_array));

    const std::vector<uint8_t> vanilla_tube_data = build_vanilla_tube_vertex_ids();
    m_vanilla_tube_vertex_count = static_cast<int>(vanilla_tube_data.size());
    m_size_in_bytes_gpu += vanilla_tube_data.size() * sizeof(uint8_t);

    glsafe(glGenVertexArrays(1, &m_vanilla_tube_vao_id));
    glsafe(glBindVertexArray(m_vanilla_tube_vao_id));
    glsafe(glGenBuffers(1, &m_vanilla_tube_vbo_id));
    glsafe(glBindBuffer(GL_ARRAY_BUFFER, m_vanilla_tube_vbo_id));
    glsafe(glBufferData(GL_ARRAY_BUFFER, vanilla_tube_data.size() * sizeof(uint8_t), vanilla_tube_data.data(), GL_STATIC_DRAW));
    glsafe(glEnableVertexAttribArray(0));
    glsafe(glVertexAttribIPointer(0, 1, GL_UNSIGNED_BYTE, 0, (const void*)0));

    glsafe(glBindBuffer(GL_ARRAY_BUFFER, curr_array_buffer));
    glsafe(glBindVertexArray(curr_vertex_array));
}

void SegmentTemplate::shutdown()
{
    if (m_vanilla_tube_vbo_id != 0) {
        glsafe(glDeleteBuffers(1, &m_vanilla_tube_vbo_id));
        m_vanilla_tube_vbo_id = 0;
    }
    if (m_vanilla_tube_vao_id != 0) {
        glsafe(glDeleteVertexArrays(1, &m_vanilla_tube_vao_id));
        m_vanilla_tube_vao_id = 0;
    }
    if (m_diamond_vbo_id != 0) {
        glsafe(glDeleteBuffers(1, &m_diamond_vbo_id));
        m_diamond_vbo_id = 0;
    }
    if (m_diamond_vao_id != 0) {
        glsafe(glDeleteVertexArrays(1, &m_diamond_vao_id));
        m_diamond_vao_id = 0;
    }
    if (m_vbo_id != 0) {
        glsafe(glDeleteBuffers(1, &m_vbo_id));
        m_vbo_id = 0;
    }
    if (m_vao_id != 0) {
        glsafe(glDeleteVertexArrays(1, &m_vao_id));
        m_vao_id = 0;
    }

    m_size_in_bytes_gpu = 0;
    m_vertex_count = 0;
    m_diamond_vertex_count = 0;
    m_vanilla_tube_vertex_count = 0;
}

void SegmentTemplate::render(size_t count)
{
    if (m_vao_id == 0 || m_vbo_id == 0 || count == 0)
        return;

    int curr_vertex_array;
    glsafe(glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &curr_vertex_array));

    glsafe(glBindVertexArray(m_vao_id));
    glsafe(glDrawArraysInstanced(GL_TRIANGLES, 0, m_vertex_count, static_cast<GLsizei>(count)));
    glsafe(glBindVertexArray(curr_vertex_array));
}

void SegmentTemplate::render_diamond(size_t count)
{
    if (m_diamond_vao_id == 0 || m_diamond_vbo_id == 0 || count == 0)
        return;

    int curr_vertex_array;
    glsafe(glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &curr_vertex_array));

    glsafe(glBindVertexArray(m_diamond_vao_id));
    glsafe(glDrawArraysInstanced(GL_TRIANGLES, 0, m_diamond_vertex_count, static_cast<GLsizei>(count)));
    glsafe(glBindVertexArray(curr_vertex_array));
}

void SegmentTemplate::render_vanilla_tube(size_t count)
{
    if (m_vanilla_tube_vao_id == 0 || m_vanilla_tube_vbo_id == 0 || count == 0)
        return;

    int curr_vertex_array;
    glsafe(glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &curr_vertex_array));

    glsafe(glBindVertexArray(m_vanilla_tube_vao_id));
    glsafe(glDrawArraysInstanced(GL_TRIANGLES, 0, m_vanilla_tube_vertex_count, static_cast<GLsizei>(count)));
    glsafe(glBindVertexArray(curr_vertex_array));
}

} // namespace libvgcode
