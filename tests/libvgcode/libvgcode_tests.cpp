#include <catch2/catch_all.hpp>

#include "extrusion_preview_harness.hpp"

TEST_CASE("libvgcode shaders compile", "[libvgcode][extrusion]")
{
    extrusion_preview::GlContext ctx(64, 64);
    REQUIRE_NOTHROW(extrusion_preview::compile_libvgcode_shaders());
}

TEST_CASE("libvgcode extrusion preview renders png", "[libvgcode][extrusion][preview]")
{
    const std::filesystem::path out = std::filesystem::temp_directory_path() / "libvgcode_extrusion_preview_test.png";
    REQUIRE_NOTHROW(extrusion_preview::render_l_corner_preview(out, 640, 480));
    REQUIRE(std::filesystem::exists(out));
    REQUIRE(std::filesystem::file_size(out) > 0);
}
