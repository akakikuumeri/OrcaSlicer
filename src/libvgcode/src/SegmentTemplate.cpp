///|/ Copyright (c) Prusa Research 2023 Enrico Turri @enricoturri1966, Pavel Mikuš @Godrak
///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#include "SegmentTemplate.hpp"
#include "OpenGLUtils.hpp"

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
}

void SegmentTemplate::shutdown()
{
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

} // namespace libvgcode
