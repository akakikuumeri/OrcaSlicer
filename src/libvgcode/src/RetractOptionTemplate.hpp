///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#ifndef VGCODE_RETRACTOPTIONTEMPLATE_HPP
#define VGCODE_RETRACTOPTIONTEMPLATE_HPP

#include "../include/Types.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace libvgcode {

// Instanced retract markers authored in millimeters (absolute world scale).
class RetractOptionTemplate
{
public:
    RetractOptionTemplate() = default;
    ~RetractOptionTemplate() { shutdown(); }
    RetractOptionTemplate(const RetractOptionTemplate& other) = delete;
    RetractOptionTemplate(RetractOptionTemplate&& other) = delete;
    RetractOptionTemplate& operator = (const RetractOptionTemplate& other) = delete;
    RetractOptionTemplate& operator = (RetractOptionTemplate&& other) = delete;

    void init();
    void shutdown();
    void render(ERetractMarkerStyle style, size_t count);

    size_t size_in_bytes_gpu() const { return m_size_in_bytes_gpu; }

private:
    struct Mesh
    {
        unsigned int vao_id{ 0 };
        unsigned int vbo_id{ 0 };
        unsigned int ibo_id{ 0 };
        size_t indices_count{ 0 };
    };

    Mesh m_radish_drop;
    size_t m_size_in_bytes_gpu{ 0 };

    static void upload_mesh(Mesh& mesh, const std::vector<float>& vertices, const std::vector<uint16_t>& indices, size_t& gpu_bytes);
    static void destroy_mesh(Mesh& mesh);
    static void draw_mesh(const Mesh& mesh, size_t count);
};

} // namespace libvgcode

#endif // VGCODE_RETRACTOPTIONTEMPLATE_HPP
