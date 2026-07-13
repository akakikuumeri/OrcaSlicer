///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#include "RetractOptionTemplate.hpp"
#include "OpenGLUtils.hpp"
#include "Utils.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace libvgcode {

namespace {

// Surface of revolution around Z. Profiles are authored in normalized marker
// units: the shader makes the widest base exactly 110% of the preceding
// extrusion width, while Z remains expressed in layer heights.
void append_lathe_profile(const std::vector<std::pair<float, float>>& zr, uint16_t sectors,
                          std::vector<float>& vertices, std::vector<uint16_t>& indices)
{
    if (zr.size() < 2)
        return;
    sectors = std::clamp<uint16_t>(sectors, 8, 32);

    const uint16_t rings = static_cast<uint16_t>(zr.size());
    const uint16_t base = static_cast<uint16_t>(vertices.size() / 6);
    const float sector_step = 2.0f * PI / float(sectors);

    for (uint16_t ri = 0; ri < rings; ++ri) {
        const float z = zr[ri].first;
        const float r = zr[ri].second;
        for (uint16_t j = 0; j <= sectors; ++j) {
            const float a = sector_step * float(j);
            const float ca = std::cos(a);
            const float sa = std::sin(a);
            const Vec3 pos = { r * ca, r * sa, z };

            // Outward normal from the profile slope (dr/dz). The previous
            // normal used r * dr/dz, which made the domes appear inside-out
            // under directional lighting.
            float drdz = 0.0f;
            if (ri == 0)
                drdz = (zr[1].second - zr[0].second) / std::max(zr[1].first - zr[0].first, 1.0e-4f);
            else if (ri + 1 == rings)
                drdz = (zr[ri].second - zr[ri - 1].second) / std::max(zr[ri].first - zr[ri - 1].first, 1.0e-4f);
            else {
                const float dz0 = zr[ri].first - zr[ri - 1].first;
                const float dz1 = zr[ri + 1].first - zr[ri - 1].first;
                drdz = (zr[ri + 1].second - zr[ri - 1].second) / std::max(dz1, 1.0e-4f);
            }

            Vec3 norm = { ca, sa, -drdz };
            if (r < 1.0e-4f)
                norm = { 0.0f, 0.0f, ri + 1 == rings ? 1.0f : -1.0f };
            const float nlen = length(norm);
            if (nlen > 1.0e-6f)
                norm = { norm[0] / nlen, norm[1] / nlen, norm[2] / nlen };
            else
                norm = { ca, sa, 0.0f };

            add_vertex(pos, norm, vertices);
        }
    }

    for (uint16_t ri = 0; ri + 1 < rings; ++ri) {
        uint16_t k1 = base + ri * (sectors + 1);
        uint16_t k2 = k1 + sectors + 1;
        for (uint16_t j = 0; j < sectors; ++j, ++k1, ++k2) {
            // Counter-clockwise when viewed from the outside. The old order
            // was inward, so GL back-face culling could leave only the
            // incorrectly lit interior of the marker visible.
            add_triangle(k1, static_cast<uint16_t>(k1 + 1), k2, indices);
            add_triangle(static_cast<uint16_t>(k1 + 1), static_cast<uint16_t>(k2 + 1), k2, indices);
        }
    }
}

void build_layered_drop_mesh(std::vector<float>& vertices, std::vector<uint16_t>& indices)
{
    // Three continuously blended tiers: a broad cabochon foot, a smaller
    // embedded cabochon, and a pointed top drop. The radius is never larger
    // than 0.5, so the shader's 1.10 * extrusion-width scale makes the lowest
    // tier 10% wider than the line immediately before the retract.
    static const std::vector<std::pair<float, float>> profile{
        { 0.00f, 0.16f }, // broad bottom cabochon, resting on the layer
        { 0.05f, 0.34f },
        { 0.13f, 0.48f },
        { 0.22f, 0.50f }, // widest tier: 1.10 * the preceding extrusion width
        { 0.34f, 0.47f },
        { 0.47f, 0.39f },
        { 0.58f, 0.33f },
        { 0.64f, 0.30f },
        // Each upper tier begins inside the radius of the lobe below it.
        // This keeps the layers embedded rather than reading as Christmas-tree
        // shelves when viewed side-on.
        { 0.67f, 0.31f }, // smaller cabochon emerges from the first tier
        { 0.74f, 0.36f },
        { 0.85f, 0.34f },
        { 0.96f, 0.29f },
        { 1.06f, 0.25f },
        { 1.10f, 0.24f },
        { 1.12f, 0.19f }, // top droplet / Hanoi-tower tier
        { 1.20f, 0.23f },
        { 1.32f, 0.19f },
        { 1.46f, 0.11f },
        { 1.60f, 0.04f },
        { 1.70f, 0.00f }, // pointed tip
    };

    append_lathe_profile(profile, 28, vertices, indices);
}

} // namespace

void RetractOptionTemplate::upload_mesh(Mesh& mesh, const std::vector<float>& vertices,
                                        const std::vector<uint16_t>& indices, size_t& gpu_bytes)
{
    if (mesh.vao_id != 0 || vertices.empty() || indices.empty())
        return;

    mesh.indices_count = indices.size();
    gpu_bytes += vertices.size() * sizeof(float);
    gpu_bytes += indices.size() * sizeof(uint16_t);

    const size_t vertex_stride = 6 * sizeof(float);
    const size_t position_offset = 0;
    const size_t normal_offset = 3 * sizeof(float);

    int curr_vertex_array = 0;
    glsafe(glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &curr_vertex_array));
    int curr_array_buffer = 0;
    glsafe(glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &curr_array_buffer));
    int curr_element_buffer = 0;
    glsafe(glGetIntegerv(GL_ELEMENT_ARRAY_BUFFER_BINDING, &curr_element_buffer));

    glsafe(glGenVertexArrays(1, &mesh.vao_id));
    glsafe(glBindVertexArray(mesh.vao_id));
    glsafe(glGenBuffers(1, &mesh.vbo_id));
    glsafe(glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo_id));
    glsafe(glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STATIC_DRAW));
    glsafe(glEnableVertexAttribArray(0));
    glsafe(glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, vertex_stride, (const void*)position_offset));
    glsafe(glEnableVertexAttribArray(1));
    glsafe(glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, vertex_stride, (const void*)normal_offset));
    glsafe(glGenBuffers(1, &mesh.ibo_id));
    glsafe(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ibo_id));
    glsafe(glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(uint16_t), indices.data(), GL_STATIC_DRAW));

    glsafe(glBindVertexArray(curr_vertex_array));
    glsafe(glBindBuffer(GL_ARRAY_BUFFER, curr_array_buffer));
    glsafe(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, curr_element_buffer));
}

void RetractOptionTemplate::destroy_mesh(Mesh& mesh)
{
    if (mesh.ibo_id != 0) {
        glsafe(glDeleteBuffers(1, &mesh.ibo_id));
        mesh.ibo_id = 0;
    }
    if (mesh.vbo_id != 0) {
        glsafe(glDeleteBuffers(1, &mesh.vbo_id));
        mesh.vbo_id = 0;
    }
    if (mesh.vao_id != 0) {
        glsafe(glDeleteVertexArrays(1, &mesh.vao_id));
        mesh.vao_id = 0;
    }
    mesh.indices_count = 0;
}

void RetractOptionTemplate::draw_mesh(const Mesh& mesh, size_t count)
{
    if (mesh.vao_id == 0 || mesh.ibo_id == 0 || mesh.indices_count == 0 || count == 0)
        return;

    int curr_vertex_array = 0;
    glsafe(glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &curr_vertex_array));
    glsafe(glBindVertexArray(mesh.vao_id));
    glsafe(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ibo_id));
    glsafe(glDrawElementsInstanced(GL_TRIANGLES, static_cast<GLsizei>(mesh.indices_count),
                                   GL_UNSIGNED_SHORT, nullptr, static_cast<GLsizei>(count)));
    glsafe(glBindVertexArray(curr_vertex_array));
}

void RetractOptionTemplate::init()
{
    if (m_layered_drop.vao_id != 0)
        return;

    std::vector<float> vertices;
    std::vector<uint16_t> indices;
    build_layered_drop_mesh(vertices, indices);
    upload_mesh(m_layered_drop, vertices, indices, m_size_in_bytes_gpu);
}

void RetractOptionTemplate::shutdown()
{
    destroy_mesh(m_layered_drop);
    m_size_in_bytes_gpu = 0;
}

void RetractOptionTemplate::render(ERetractMarkerStyle /*style*/, size_t count)
{
    if (count == 0)
        return;
    draw_mesh(m_layered_drop, count);
}

} // namespace libvgcode
