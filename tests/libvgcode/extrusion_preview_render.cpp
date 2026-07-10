// Fast offline preview for libvgcode extrusion tubes + exterior gore wedges.
// Build only this target while iterating on shaders:
//   cmake --build build --config Release --target extrusion_preview_render
//   build/tests/libvgcode/Release/extrusion_preview_render.exe

#include "extrusion_preview_harness.hpp"

#include <iostream>

int main(int argc, char* argv[])
{
    try {
        std::filesystem::path out_l       = "extrusion_preview_l_corner.png";
        std::filesystem::path out_arc     = "extrusion_preview_gentle_arc.png";
        std::filesystem::path out_grazing = "extrusion_preview_grazing.png";
        std::filesystem::path out_lod     = "extrusion_preview_arc_lod.png";

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--out-l" && i + 1 < argc)
                out_l = argv[++i];
            else if (arg == "--out-arc" && i + 1 < argc)
                out_arc = argv[++i];
            else if (arg == "--out-grazing" && i + 1 < argc)
                out_grazing = argv[++i];
            else if (arg == "--out-lod" && i + 1 < argc)
                out_lod = argv[++i];
            else if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: extrusion_preview_render [--out-l path] [--out-arc path] [--out-grazing path] [--out-lod path]\n";
                return 0;
            }
        }

        extrusion_preview::render_l_corner_preview(out_l);
        std::cout << "Wrote " << out_l << '\n';

        extrusion_preview::render_arc_preview(out_arc);
        std::cout << "Wrote " << out_arc << '\n';

        extrusion_preview::render_grazing_preview(out_grazing);
        std::cout << "Wrote " << out_grazing << '\n';

        extrusion_preview::render_arc_lod_preview(out_lod);
        std::cout << "Wrote " << out_lod << '\n';

        extrusion_preview::render_zigzag_preview("extrusion_preview_zigzag.png");
        std::cout << "Wrote extrusion_preview_zigzag.png\n";

        extrusion_preview::render_zigzag_closeup_preview("extrusion_preview_zigzag_close.png");
        std::cout << "Wrote extrusion_preview_zigzag_close.png\n";

        extrusion_preview::render_field_grazing_preview("extrusion_preview_field_grazing.png");
        std::cout << "Wrote extrusion_preview_field_grazing.png\n";

        extrusion_preview::render_field_lod_report("extrusion_preview_field_full.png",
                                                   "extrusion_preview_field_lod.png");
        std::cout << "Wrote extrusion_preview_field_full.png / extrusion_preview_field_lod.png\n";

        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "extrusion_preview_render failed: " << ex.what() << '\n';
        return 1;
    }
}
