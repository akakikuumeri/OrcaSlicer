///|/ Copyright (c) Prusa Research 2023 Enrico Turri @enricoturri1966, Pavel Mikuš @Godrak
///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#ifndef VGCODE_SEGMENTTEMPLATE_HPP
#define VGCODE_SEGMENTTEMPLATE_HPP

#include <cstddef>

namespace libvgcode {

//
// Unit cube used as a per-chunk AABB proxy for SDF capsule raymarching.
// The vertex shader expands each instance to bound one polyline chunk.
//
class SegmentTemplate
{
public:
    SegmentTemplate() = default;
    ~SegmentTemplate() { shutdown(); }
    SegmentTemplate(const SegmentTemplate& other) = delete;
    SegmentTemplate(SegmentTemplate&& other) = delete;
    SegmentTemplate& operator = (const SegmentTemplate& other) = delete;
    SegmentTemplate& operator = (SegmentTemplate&& other) = delete;

    void init();
    void shutdown();
    void render(size_t count);
    // Four-sided, open-ended prism used by the conservative inner-depth
    // prepass. Its diamond cross section is strictly inside every supported
    // detailed bead profile, so it can only hide work, never visible material.
    void render_diamond(size_t count);
    // Eight-vertex instanced "spike" prism -- the pre-raymarch, real-geometry
    // extrusion tube (rasterized triangles, no SDF march). Its vertex shader
    // expands each instance to the actual visible bead shape with billboarded
    // caps at joints. Used as the cheap interactive preview while the camera
    // is moving; see ViewerImpl::render_segments_fast_preview.
    void render_vanilla_tube(size_t count);

    size_t size_in_bytes_gpu() const { return m_size_in_bytes_gpu; }

private:
    unsigned int m_vao_id{ 0 };
    unsigned int m_vbo_id{ 0 };
    int m_vertex_count{ 0 };
    unsigned int m_diamond_vao_id{ 0 };
    unsigned int m_diamond_vbo_id{ 0 };
    int m_diamond_vertex_count{ 0 };
    unsigned int m_vanilla_tube_vao_id{ 0 };
    unsigned int m_vanilla_tube_vbo_id{ 0 };
    int m_vanilla_tube_vertex_count{ 0 };
    size_t m_size_in_bytes_gpu{ 0 };
};

} // namespace libvgcode

#endif // VGCODE_SEGMENTTEMPLATE_HPP
