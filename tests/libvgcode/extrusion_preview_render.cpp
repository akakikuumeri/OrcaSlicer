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

        std::filesystem::path gcode_in;
        std::filesystem::path gcode_out = "extrusion_preview_gcode.png";
        bool bench = false;
        bool profile_extreme = false;
        bool profile_extreme_inner_core_depth_guard = true;
        bool retract_marker_scene = false;
        std::filesystem::path retract_marker_out = "extrusion_preview_retract_marker.png";
        bool weld_bead_scene = false;
        std::filesystem::path weld_bead_out = "extrusion_preview_weld_bead_close.png";
        bool fast_preview_scene = false;
        std::filesystem::path fast_preview_full_out = "extrusion_preview_fast_preview_full.png";
        std::filesystem::path fast_preview_fast_out = "extrusion_preview_fast_preview_fast.png";
        bool top_reflection_scene = false;
        std::filesystem::path top_reflection_out = "extrusion_preview_top_reflection.png";
        std::filesystem::path top_reflection_baseline_out = "extrusion_preview_top_reflection_baseline.png";
        bool inner_core_depth_diff = false;
        std::filesystem::path inner_core_depth_diff_dir = ".";
        bool shading_match = false;
        std::filesystem::path shading_match_dir = "shading-match-scenes";
        bool tight_proxy_equivalence = false;
        bool chunk_debug_inspector = false;
        bool collinear_render_coalescing = false;
        bool inner_core_depth_equivalence = false;
        bool progressive_equivalence = false;
        bool benchy_scenes = false;
        bool benchy_individual_edge_sdf = false;
        bool benchy_skinny_chunk_sdf = false;
        bool benchy_top_reflection = false;
        std::filesystem::path benchy_top_reflection_out = "benchy_top_reflection.png";
        std::filesystem::path benchy_scene_dir = "benchy-scenes";
        std::filesystem::path gcode_bench;
        float gcode_bench_half_h = 3.f;
        float gcode_bench_offset_x = 0.f;
        float gcode_bench_offset_y = 0.f;
        bool gcode_bench_layer_scaling = false;
        int gcode_bench_profile_mode = 0;
        bool gcode_bench_chunk_scaling = false;
        bool gcode_bench_tight_proxy = false;
        bool gcode_bench_individual_edge_sdf = false;
        bool gcode_bench_skinny_chunk_sdf = false;
        bool gcode_bench_inner_core_depth_guard = true;
        bool gcode_bench_frame_breakdown = false;
        int gcode_bench_max_chunk_vertices = 8;

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--bench")
                bench = true;
            else if (arg == "--profile-extreme")
                profile_extreme = true;
            else if (arg == "--profile-extreme-no-inner-core-depth-guard")
                profile_extreme_inner_core_depth_guard = false;
            else if (arg == "--retract-marker-scene") {
                retract_marker_scene = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    retract_marker_out = argv[++i];
            }
            else if (arg == "--weld-bead-scene") {
                weld_bead_scene = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    weld_bead_out = argv[++i];
            }
            else if (arg == "--fast-preview-scene") {
                fast_preview_scene = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    fast_preview_full_out = argv[++i];
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    fast_preview_fast_out = argv[++i];
            }
            else if (arg == "--top-reflection-scene") {
                top_reflection_scene = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    top_reflection_out = argv[++i];
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    top_reflection_baseline_out = argv[++i];
            }
            else if (arg == "--inner-core-depth-diff") {
                inner_core_depth_diff = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    inner_core_depth_diff_dir = argv[++i];
            }
            else if (arg == "--shading-match") {
                shading_match = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    shading_match_dir = argv[++i];
            }
            else if (arg == "--tight-proxy-equivalence")
                tight_proxy_equivalence = true;
            else if (arg == "--chunk-debug-inspector")
                chunk_debug_inspector = true;
            else if (arg == "--collinear-render-coalescing")
                collinear_render_coalescing = true;
            else if (arg == "--inner-core-depth-equivalence")
                inner_core_depth_equivalence = true;
            else if (arg == "--progressive-equivalence")
                progressive_equivalence = true;
            else if (arg == "--benchy" || arg == "--benchy-scenes") {
                benchy_scenes = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    benchy_scene_dir = argv[++i];
            }
            else if (arg == "--benchy-individual-edge-sdf") {
                benchy_scenes = true;
                benchy_individual_edge_sdf = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    benchy_scene_dir = argv[++i];
            }
            else if (arg == "--benchy-skinny-chunk-sdf") {
                benchy_scenes = true;
                benchy_skinny_chunk_sdf = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    benchy_scene_dir = argv[++i];
            }
            else if (arg == "--benchy-top-reflection") {
                benchy_top_reflection = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                    benchy_top_reflection_out = argv[++i];
            }
            else if (arg == "--gcode-bench" && i + 1 < argc)
                gcode_bench = argv[++i];
            else if (arg == "--gcode-bench-zoom" && i + 1 < argc)
                gcode_bench_half_h = std::stof(argv[++i]);
            else if (arg == "--gcode-bench-offset" && i + 2 < argc) {
                gcode_bench_offset_x = std::stof(argv[++i]);
                gcode_bench_offset_y = std::stof(argv[++i]);
            }
            else if (arg == "--gcode-bench-layer-scaling")
                gcode_bench_layer_scaling = true;
            else if (arg == "--gcode-bench-profile-mode" && i + 1 < argc)
                gcode_bench_profile_mode = std::stoi(argv[++i]);
            else if (arg == "--gcode-bench-chunk-scaling")
                gcode_bench_chunk_scaling = true;
            else if (arg == "--gcode-bench-max-chunk-vertices" && i + 1 < argc)
                gcode_bench_max_chunk_vertices = std::stoi(argv[++i]);
            else if (arg == "--gcode-bench-tight-proxy")
                gcode_bench_tight_proxy = true;
            else if (arg == "--gcode-bench-individual-edge-sdf")
                gcode_bench_individual_edge_sdf = true;
            else if (arg == "--gcode-bench-skinny-chunk-sdf")
                gcode_bench_skinny_chunk_sdf = true;
            else if (arg == "--gcode-bench-no-inner-core-depth-guard")
                gcode_bench_inner_core_depth_guard = false;
            else if (arg == "--gcode-bench-frame-breakdown")
                gcode_bench_frame_breakdown = true;
            else if (arg == "--gcode" && i + 1 < argc)
                gcode_in = argv[++i];
            else if (arg == "--gcode-out" && i + 1 < argc)
                gcode_out = argv[++i];
            else if (arg == "--out-l" && i + 1 < argc)
                out_l = argv[++i];
            else if (arg == "--out-arc" && i + 1 < argc)
                out_arc = argv[++i];
            else if (arg == "--out-grazing" && i + 1 < argc)
                out_grazing = argv[++i];
            else if (arg == "--out-lod" && i + 1 < argc)
                out_lod = argv[++i];
            else if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: extrusion_preview_render [--benchy-scenes [output-dir]] [--benchy-individual-edge-sdf [output-dir]] [--benchy-skinny-chunk-sdf [output-dir]] [--retract-marker-scene [output]] [--weld-bead-scene [output]] [--fast-preview-scene [full-output] [fast-output]] [--top-reflection-scene [output] [baseline-output]] [--tight-proxy-equivalence] [--chunk-debug-inspector] [--collinear-render-coalescing] [--inner-core-depth-equivalence] [--gcode-bench path]"
                             " [--gcode-bench-tight-proxy] [--gcode-bench-max-chunk-vertices n]"
                             " [--gcode-bench-individual-edge-sdf]"
                             " [--gcode-bench-skinny-chunk-sdf]"
                             " [--gcode-bench-no-inner-core-depth-guard]"
                             " [--gcode-bench-frame-breakdown]"
                             " [--out-l path] [--out-arc path] [--out-grazing path] [--out-lod path]\n";
                return 0;
            }
        }

        if (bench) {
            extrusion_preview::run_render_benchmark();
            return 0;
        }
        if (profile_extreme) {
            extrusion_preview::run_profile_extreme(150, 0.45f, 16, profile_extreme_inner_core_depth_guard);
            return 0;
        }
        if (retract_marker_scene) {
            extrusion_preview::verify_retract_marker_visibility();
            extrusion_preview::render_retract_marker_preview(retract_marker_out);
            std::cout << "Wrote " << retract_marker_out << '\n';
            return 0;
        }
        if (weld_bead_scene) {
            extrusion_preview::render_weld_bead_closeup_preview(weld_bead_out);
            std::cout << "Wrote " << weld_bead_out << '\n';
            return 0;
        }
        if (fast_preview_scene) {
            extrusion_preview::render_fast_preview_scene(fast_preview_full_out, fast_preview_fast_out);
            std::cout << "Wrote " << fast_preview_full_out << " and " << fast_preview_fast_out << '\n';
            return 0;
        }
        if (top_reflection_scene) {
            extrusion_preview::render_top_reflection_preview(top_reflection_out, top_reflection_baseline_out);
            std::cout << "Wrote " << top_reflection_out << " and " << top_reflection_baseline_out << '\n';
            return 0;
        }
        if (inner_core_depth_diff) {
            extrusion_preview::dump_inner_core_depth_diff(inner_core_depth_diff_dir);
            return 0;
        }
        if (shading_match) {
            std::cout << "Searching: fast/vanilla preview -> current raymarch settings...\n";
            const extrusion_preview::ShadingMatchResult a = extrusion_preview::match_fast_to_raymarch();
            std::cout << "  baseline mean delta: " << a.baseline_score << ", matched mean delta: " << a.matched_score << '\n';
            std::cout << "  candidate fast_ambient=" << a.fast.ambient << " fast_diffuse=" << a.fast.diffuse
                      << " fast_specular=" << a.fast.specular << " fast_shininess=" << a.fast.shininess << '\n';

            std::cout << "Searching: raymarch settings -> fast/vanilla preview...\n";
            const extrusion_preview::ShadingMatchResult b = extrusion_preview::match_raymarch_to_fast();
            std::cout << "  baseline mean delta: " << b.baseline_score << ", matched mean delta: " << b.matched_score << '\n';
            std::cout << "  candidate ambient=" << b.ray.ambient << " diffuse=" << b.ray.diffuse
                      << " specular=" << b.ray.specular << " shininess=" << b.ray.shininess
                      << " (backlight/rim/window_reflection forced off for this match)\n";

            extrusion_preview::dump_shading_match_scenes(shading_match_dir, a, b);
            std::cout << "Wrote comparison scenes to " << shading_match_dir << '\n';
            return 0;
        }
        if (tight_proxy_equivalence) {
            const extrusion_preview::ImageDifference difference = extrusion_preview::compare_tight_proxy_to_parent_chunk();
            std::cout << "tight proxy comparison: " << difference.changed_pixels << " changed pixels, max channel delta "
                      << int(difference.max_channel_delta) << ", mean channel delta " << difference.mean_channel_delta << '\n';
            return difference.changed_pixels < 20000 && difference.mean_channel_delta < 0.05 ? 0 : 1;
        }
        if (chunk_debug_inspector) {
            extrusion_preview::verify_chunk_debug_inspector();
            std::cout << "chunk debug inspector metadata verified\n";
            return 0;
        }
        if (collinear_render_coalescing) {
            const extrusion_preview::CollinearRenderCoalescingResult result =
                extrusion_preview::verify_collinear_render_coalescing();
            const extrusion_preview::ImageDifference& difference = result.image_difference;
            std::cout << "collinear coalescing: " << result.tight_proxy_instances << " tight proxy instance(s), "
                      << difference.changed_pixels << " changed pixels, max channel delta "
                      << int(difference.max_channel_delta) << ", mean channel delta " << difference.mean_channel_delta << '\n';
            return result.tight_proxy_instances == 1 && difference.changed_pixels < 32 &&
                   difference.mean_channel_delta < 0.01 ? 0 : 1;
        }
        if (inner_core_depth_equivalence) {
            const extrusion_preview::ImageDifference difference = extrusion_preview::compare_inner_core_depth_to_baseline();
            std::cout << "inner core depth comparison: " << difference.changed_pixels << " changed pixels, max channel delta "
                      << int(difference.max_channel_delta) << ", mean channel delta " << difference.mean_channel_delta << '\n';
            return difference.changed_pixels < 200 && difference.mean_channel_delta < 0.005 ? 0 : 1;
        }
        if (progressive_equivalence) {
            const extrusion_preview::ImageDifference difference = extrusion_preview::compare_progressive_to_single_pass();
            std::cout << "progressive comparison: " << difference.changed_pixels << " changed pixels, max channel delta "
                      << int(difference.max_channel_delta) << ", mean channel delta " << difference.mean_channel_delta << '\n';
            // Apple's OpenGL driver may round a single shared-edge fragment one
            // color step differently across otherwise identical draw calls.
            return difference.changed_pixels <= 4 && difference.max_channel_delta <= 1 ? 0 : 1;
        }
        if (benchy_scenes) {
            extrusion_preview::render_benchy_scene_set(VGCODE_BENCHY_GCODE_PATH, benchy_scene_dir,
                                                        benchy_individual_edge_sdf, benchy_skinny_chunk_sdf);
            return 0;
        }
        if (benchy_top_reflection) {
            extrusion_preview::render_benchy_top_reflection(VGCODE_BENCHY_GCODE_PATH, benchy_top_reflection_out);
            std::cout << "Wrote " << benchy_top_reflection_out << '\n';
            return 0;
        }
        if (!gcode_bench.empty()) {
            if (gcode_bench_frame_breakdown) {
                extrusion_preview::run_gcode_frame_breakdown(gcode_bench, gcode_bench_max_chunk_vertices,
                                                             gcode_bench_tight_proxy, gcode_bench_inner_core_depth_guard);
                return 0;
            }
            if (gcode_bench_chunk_scaling) {
                extrusion_preview::run_gcode_chunk_scaling(gcode_bench);
                return 0;
            }
            extrusion_preview::run_gcode_benchmark(gcode_bench, gcode_bench_half_h, gcode_bench_offset_x,
                                                   gcode_bench_offset_y, gcode_bench_layer_scaling, gcode_bench_profile_mode,
                                                   gcode_bench_max_chunk_vertices, gcode_bench_tight_proxy,
                                                   gcode_bench_inner_core_depth_guard, gcode_bench_individual_edge_sdf,
                                                   gcode_bench_skinny_chunk_sdf);
            return 0;
        }

        // Real g-code scene: when given, render only it (fast iteration loop).
        if (!gcode_in.empty()) {
            extrusion_preview::render_gcode_file_preview(gcode_in, gcode_out);
            std::cout << "Wrote " << gcode_out << '\n';
            return 0;
        }

        extrusion_preview::render_l_corner_preview(out_l);
        std::cout << "Wrote " << out_l << '\n';

        extrusion_preview::render_arc_preview(out_arc);
        std::cout << "Wrote " << out_arc << '\n';

        extrusion_preview::render_grazing_preview(out_grazing);
        std::cout << "Wrote " << out_grazing << '\n';

        extrusion_preview::render_arc_lod_preview(out_lod);
        std::cout << "Wrote " << out_lod << '\n';

        extrusion_preview::render_arc_tight_chunk_preview("extrusion_preview_arc_tight_chunk.png");
        std::cout << "Wrote extrusion_preview_arc_tight_chunk.png\n";

        extrusion_preview::render_zigzag_preview("extrusion_preview_zigzag.png");
        std::cout << "Wrote extrusion_preview_zigzag.png\n";

        extrusion_preview::render_acute_transition_preview("extrusion_preview_acute_transition.png");
        std::cout << "Wrote extrusion_preview_acute_transition.png\n";

        extrusion_preview::render_zigzag_closeup_preview("extrusion_preview_zigzag_close.png");
        std::cout << "Wrote extrusion_preview_zigzag_close.png\n";

        extrusion_preview::render_chunked_line_preview("extrusion_preview_chunked_line.png");
        std::cout << "Wrote extrusion_preview_chunked_line.png\n";

        extrusion_preview::render_chunk_row_preview("extrusion_preview_chunk_row.png");
        std::cout << "Wrote extrusion_preview_chunk_row.png\n";

        extrusion_preview::render_chunk_debug_tint_preview("extrusion_preview_chunk_debug_tint.png");
        std::cout << "Wrote extrusion_preview_chunk_debug_tint.png\n";

        extrusion_preview::render_variable_width_preview("extrusion_preview_var_width.png");
        std::cout << "Wrote extrusion_preview_var_width.png\n";

        extrusion_preview::render_var_width_field_preview("extrusion_preview_var_width_field.png");
        std::cout << "Wrote extrusion_preview_var_width_field.png\n";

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
