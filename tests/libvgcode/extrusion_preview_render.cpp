// Fast offline preview for libvgcode extrusion tubes + exterior gore wedges.
// Build only this target while iterating on shaders:
//   cmake --build build --config Release --target extrusion_preview_render
//   build/tests/libvgcode/Release/extrusion_preview_render.exe

#include "extrusion_preview_harness.hpp"

#include <iostream>

int main(int argc, char* argv[])
{
    try {
        std::filesystem::path out_l    = "extrusion_preview_l_corner.png";
        std::filesystem::path out_arc  = "extrusion_preview_gentle_arc.png";

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--out-l" && i + 1 < argc)
                out_l = argv[++i];
            else if (arg == "--out-arc" && i + 1 < argc)
                out_arc = argv[++i];
            else if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: extrusion_preview_render [--out-l path] [--out-arc path]\n";
                return 0;
            }
        }

        extrusion_preview::render_l_corner_preview(out_l);
        std::cout << "Wrote " << out_l << '\n';

        extrusion_preview::render_arc_preview(out_arc);
        std::cout << "Wrote " << out_arc << '\n';

        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "extrusion_preview_render failed: " << ex.what() << '\n';
        return 1;
    }
}
