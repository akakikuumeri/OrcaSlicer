///|/ Copyright (c) Prusa Research 2023 Enrico Turri @enricoturri1966, Pavel Mikuš @Godrak
///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#ifndef VGCODE_VIEWERIMPL_HPP
#define VGCODE_VIEWERIMPL_HPP

#include "Settings.hpp"
#include "SegmentTemplate.hpp"
#include "RetractOptionTemplate.hpp"
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
#include "CogMarker.hpp"
#include "ToolMarker.hpp"
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
#include "../include/PathVertex.hpp"
#include "../include/ColorRange.hpp"
#include "../include/ColorPrint.hpp"
#include "Bitset.hpp"
#include "ViewRange.hpp"
#include "Layers.hpp"
#include "ExtrusionRoles.hpp"

#include <string>
#include <optional>

namespace libvgcode {

struct GCodeInputData;

class ViewerImpl
{
public:
    ViewerImpl();
    ~ViewerImpl() { shutdown(); }
    ViewerImpl(const ViewerImpl& other) = delete;
    ViewerImpl(ViewerImpl&& other) = delete;
    ViewerImpl& operator = (const ViewerImpl& other) = delete;
    ViewerImpl& operator = (ViewerImpl&& other) = delete;

    //
    // Initialize shaders, uniform indices and segment geometry.
    //
    void init(const std::string& opengl_context_version);
    //
    // Release the resources used by the viewer.
    //
    void shutdown();
    //
    // Reset all caches and free gpu memory.
    //
    void reset();
    //
    // Setup all the variables used for visualization of the toolpaths
    // from the given gcode data.
    //
    void load(GCodeInputData&& gcode_data);

    //
    // Update the visibility property of toolpaths in dependence
    // of the current settings
    //
    void update_enabled_entities();
    //
    // Update the color of toolpaths in dependence of the current
    // view type and settings
    //
    void update_colors();
    void update_colors_texture();

    //
    // Render the toolpaths
    //
    void render(const Mat4x4& view_matrix, const Mat4x4& projection_matrix);
    ProgressiveRenderResult render_progressive(const Mat4x4& view_matrix,
                                               const Mat4x4& projection_matrix,
                                               size_t offset, size_t max_instances);
    // Cheap stand-in for render(): draws only the conservative inner-core
    // diamond mesh, shaded, and skips the SDF raymarch entirely. Intended
    // for camera-drag frames where the full result can't keep up; see
    // GCodeViewer::render_interactive_toolpaths in the app for the caller.
    void render_fast_preview(const Mat4x4& view_matrix, const Mat4x4& projection_matrix);
    void set_frame_profiling_enabled(bool enabled) { m_frame_profiling_enabled = enabled; }
    const FrameRenderProfile& get_last_frame_profile() const { return m_last_frame_profile; }
    void set_fragment_profile_mode(int mode) { m_fragment_profile_mode = mode < 0 ? 0 : (mode > 3 ? 3 : mode); }

    EViewType get_view_type() const { return m_settings.view_type; }
    void set_view_type(EViewType type);

    ETimeMode get_time_mode() const { return m_settings.time_mode; }
    void set_time_mode(ETimeMode mode);

    const Interval& get_layers_view_range() const { return m_layers.get_view_range(); }
    void set_layers_view_range(const Interval& range) { set_layers_view_range(range[0], range[1]); }
    void set_layers_view_range(Interval::value_type min, Interval::value_type max);

    bool is_top_layer_only_view_range() const { return m_settings.top_layer_only_view_range; }
    void toggle_top_layer_only_view_range();

    bool is_spiral_vase_mode() const { return m_settings.spiral_vase_mode; }

    std::vector<ETimeMode> get_time_modes() const;

    size_t get_layers_count() const { return m_layers.count(); }
    float get_layer_z(size_t layer_id) const { return m_layers.get_layer_z(layer_id); }
    std::vector<float> get_layers_zs() const { return m_layers.get_zs(); }

    size_t get_layer_id_at(float z) const { return m_layers.get_layer_id_at(z); }

    size_t get_used_extruders_count() const { return m_used_extruders.size(); }
    std::vector<uint8_t> get_used_extruders_ids() const;

    size_t get_color_prints_count(uint8_t extruder_id) const;
    std::vector<ColorPrint> get_color_prints(uint8_t extruder_id) const;

    AABox get_bounding_box(const std::vector<EMoveType>& types = {
        EMoveType::Retract, EMoveType::Unretract, EMoveType::Seam, EMoveType::ToolChange,
        EMoveType::ColorChange, EMoveType::PausePrint, EMoveType::CustomGCode, EMoveType::Travel,
        EMoveType::Wipe, EMoveType::Extrude }) const;
    AABox get_extrusion_bounding_box(const std::vector<EGCodeExtrusionRole>& roles = {
        EGCodeExtrusionRole::Perimeter, EGCodeExtrusionRole::ExternalPerimeter, EGCodeExtrusionRole::OverhangPerimeter,
        EGCodeExtrusionRole::InternalInfill, EGCodeExtrusionRole::SolidInfill, EGCodeExtrusionRole::TopSolidInfill,
        EGCodeExtrusionRole::Ironing, EGCodeExtrusionRole::BridgeInfill, EGCodeExtrusionRole::GapFill,
        EGCodeExtrusionRole::Skirt, EGCodeExtrusionRole::SupportMaterial, EGCodeExtrusionRole::SupportMaterialInterface,
        EGCodeExtrusionRole::WipeTower, EGCodeExtrusionRole::Custom,
        // ORCA
        EGCodeExtrusionRole::BottomSurface, EGCodeExtrusionRole::InternalBridgeInfill, EGCodeExtrusionRole::Brim,
        EGCodeExtrusionRole::SupportTransition, EGCodeExtrusionRole::Mixed
    }) const;

    bool is_option_visible(EOptionType type) const;
    void toggle_option_visibility(EOptionType type);

    bool is_extrusion_role_visible(EGCodeExtrusionRole role) const;
    void toggle_extrusion_role_visibility(EGCodeExtrusionRole role);

    const ExtrusionRenderSettings& get_extrusion_render_settings() const { return m_settings.extrusion_render; }
    void set_extrusion_render_settings(const ExtrusionRenderSettings& settings);
    void set_screen_px_per_mm(float px_per_mm) { m_screen_px_per_mm = px_per_mm > 0.0f ? px_per_mm : 0.0f; }

    const RetractMarkerSettings& get_retract_marker_settings() const { return m_settings.retract_marker; }
    void set_retract_marker_settings(const RetractMarkerSettings& settings);

    const Interval& get_view_full_range() const { return m_view_range.get_full(); }
    const Interval& get_view_enabled_range() const { return m_view_range.get_enabled(); }
    const Interval& get_view_visible_range() const { return m_view_range.get_visible(); }
    void set_view_visible_range(Interval::value_type min, Interval::value_type max);

    size_t get_vertices_count() const { return m_vertices.size(); }
    const PathVertex& get_current_vertex() const { return get_vertex_at(get_current_vertex_id()); }
    size_t get_current_vertex_id() const { return static_cast<size_t>(m_view_range.get_visible()[1]); }
    const PathVertex& get_vertex_at(size_t id) const {
        return (id < m_vertices.size()) ? m_vertices[id] : PathVertex::DUMMY_PATH_VERTEX;
    }
    // Returns the full source-edge interval folded into the render-only
    // straight span containing source_edge. The G-code timeline itself is not
    // folded; this is for render diagnostics such as the tight-proxy overlay.
    bool get_coalesced_render_run(size_t source_edge, Interval& source_edges) const;
    bool get_extrusion_chunk_debug_info(size_t source_edge, ExtrusionChunkDebugInfo& info) const;
    void set_debug_highlighted_chunk(size_t render_start);
    float get_estimated_time() const { return m_total_time[static_cast<size_t>(m_settings.time_mode)]; }
    float get_estimated_time_at(size_t id) const;
    Color get_vertex_color(const PathVertex& vertex) const;

    size_t get_extrusion_roles_count() const { return m_extrusion_roles.get_roles_count(); }
    std::vector<EGCodeExtrusionRole> get_extrusion_roles() const { return m_extrusion_roles.get_roles(); }
    float get_extrusion_role_estimated_time(EGCodeExtrusionRole role) const { return m_extrusion_roles.get_time(role, m_settings.time_mode); }

    size_t get_options_count() const { return m_options.size(); }
    const std::vector<EOptionType>& get_options() const { return m_options; }

    float get_travels_estimated_time() const { return m_travels_time[static_cast<size_t>(m_settings.time_mode)]; }
    std::vector<float> get_layers_estimated_times() const { return m_layers.get_times(m_settings.time_mode); }

    size_t get_tool_colors_count() const { return m_tool_colors.size(); }
    const Palette& get_tool_colors() const { return m_tool_colors; }
    void set_tool_colors(const Palette& colors);

    size_t get_color_print_colors_count() const { return m_color_print_colors.size(); }
    const Palette& get_color_print_colors() const { return m_color_print_colors; }
    void set_color_print_colors(const Palette& colors);

    const Color& get_extrusion_role_color(EGCodeExtrusionRole role) const;
    void set_extrusion_role_color(EGCodeExtrusionRole role, const Color& color);
    void reset_default_extrusion_roles_colors();

    const Color& get_option_color(EOptionType type) const;
    void set_option_color(EOptionType type, const Color& color);
    void reset_default_options_colors();

    const ColorRange& get_color_range(EViewType type) const;
    void set_color_range_palette(EViewType type, const Palette& palette);

    float get_travels_radius() const { return m_travels_radius; }
    void set_travels_radius(float radius);
    float get_wipes_radius() const { return m_wipes_radius; }
    void set_wipes_radius(float radius);

    size_t get_used_cpu_memory() const;
    size_t get_used_gpu_memory() const;

#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    Vec3 get_cog_marker_position() const { return m_cog_marker.get_position(); }

    float get_cog_marker_scale_factor() const { return m_cog_marker_scale_factor; }
    void set_cog_marker_scale_factor(float factor) { m_cog_marker_scale_factor = std::max(factor, 0.001f); }

    const Vec3& get_tool_marker_position() const { return m_tool_marker.get_position(); }

    float get_tool_marker_offset_z() const { return m_tool_marker.get_offset_z(); }
    void set_tool_marker_offset_z(float offset_z) { m_tool_marker.set_offset_z(offset_z); }

    float get_tool_marker_scale_factor() const { return m_tool_marker_scale_factor; }
    void set_tool_marker_scale_factor(float factor) { m_tool_marker_scale_factor = std::max(factor, 0.001f); }

    const Color& get_tool_marker_color() const { return m_tool_marker.get_color(); }
    void set_tool_marker_color(const Color& color) { m_tool_marker.set_color(color); }

    float get_tool_marker_alpha() const { return m_tool_marker.get_alpha(); }
    void set_tool_marker_alpha(float alpha) { m_tool_marker.set_alpha(alpha); }
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

private:
    //
    // Settings used to render the toolpaths
    //
    Settings m_settings;
    //
    // Detected layers
    //
    Layers m_layers;
    //
    // Detected extrusion roles
    //
    ExtrusionRoles m_extrusion_roles;
    //
    // Detected options
    //
    std::vector<EOptionType> m_options;
    //
    // Detected used extruders ids
    //
    std::map<uint8_t, std::vector<ColorPrint>> m_used_extruders;
    //
    // Vertices ranges for visualization
    //
    ViewRange m_view_range;
    //
    // Detected total moves times
    //
    std::array<float, TIME_MODES_COUNT> m_total_time{ 0.0f, 0.0f };
    //
    // Detected travel moves times
    //
    std::array<float, TIME_MODES_COUNT> m_travels_time{ 0.0f, 0.0f };
    //
    // Radius of cylinders used to render travel moves segments
    //
    float m_travels_radius{ DEFAULT_TRAVELS_RADIUS_MM };
    //
    // Radius of cylinders used to render wipe moves segments
    //
    float m_wipes_radius{ DEFAULT_WIPES_RADIUS_MM };
    //
    // Pixels per world millimetre (from camera); drives screen-size LOD.
    //
    float m_screen_px_per_mm{ 0.0f };
    //
    // Palette used to render extrusion roles
    //
    std::array<Color, size_t(EGCodeExtrusionRole::COUNT)> m_extrusion_roles_colors;
    //
    // Palette used to render options
    //
    std::array<Color, size_t(EOptionType::COUNT)> m_options_colors;

    bool m_initialized{ false };

    //
    // The OpenGL element used to represent all toolpath segments
    //
    SegmentTemplate m_segment_template;
    //
    // The OpenGL element used to represent all option markers (extrusion puck)
    //
    RetractOptionTemplate m_retract_option_template;
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    //
    // The OpenGL element used to represent the center of gravity
    //
    CogMarker m_cog_marker;
    float m_cog_marker_scale_factor{ 1.0f };
    //
    // The OpenGL element used to represent the tool nozzle
    //
    ToolMarker m_tool_marker;
    float m_tool_marker_scale_factor{ 1.0f };
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    //
    // cpu buffer to store vertices
    //
    std::vector<PathVertex> m_vertices;

    // CPU cache of render geometry. The first m_vertices.size() entries map
    // one-to-one to G-code vertices; load() appends a few render-only endpoints
    // for strictly collinear extrusion runs.
    std::vector<std::array<float, 4>> m_positions_cpu;
    std::vector<std::array<float, 4>> m_hwa_cpu;

    // Source vertex for each GPU/render vertex. This keeps colours, the layer
    // dimming pass, and the public playback timeline in the original G-code
    // domain even when a whole straight run is rendered as one edge.
    std::vector<uint32_t> m_render_vertex_sources;

    struct CollinearRenderRun
    {
        uint32_t first_source_edge{ 0 };
        uint32_t last_source_edge{ 0 };
        uint32_t source_edge_count{ 0 };
        uint32_t render_start{ 0 }; // First core vertex in m_positions_cpu.
        uint32_t extension_bits{ 0 };
    };

    // Render-only coalesced straight extrusion spans. The lookup stores the
    // run index plus one (zero means the source edge begins no coalesced run).
    std::vector<CollinearRenderRun> m_collinear_render_runs;
    std::vector<uint32_t> m_collinear_run_at_source_edge;

    struct DebugChunkRecord
    {
        ExtrusionChunkDebugInfo info;
        uint32_t render_start{ 0 };
    };
    // Rebuilt with the enabled GPU chunks, so it describes exactly the
    // currently visible render stream rather than a source-G-code estimate.
    std::vector<DebugChunkRecord> m_debug_chunks;
    int m_debug_highlighted_chunk_start{ -1 };

    // Adjacent-vertex distance, precomputed once at load() so that rebuilding
    // the enabled-chunk list on a layer-slider move (update_enabled_entities)
    // does not repeat sqrt for every edge in the newly visible range.
    // m_edge_length_mm[i] = distance from vertex i to vertex i+1.
    std::vector<float> m_edge_length_mm;

    // Cache for the colors to reduce the need to recalculate colors of all the vertices.
    std::vector<float> m_vertices_colors;
    // Per-display-colour rank from its first occurrence in the input G-code.
    // Values are normalized into the 0..1 micrometre overlap tie-break range.
    std::vector<float> m_vertices_color_orders;

    //
    // Variables used for toolpaths visibiliity
    //
    BitSet<> m_valid_lines_bitset;
    //
    // Variables used for toolpaths coloring
    //
    std::optional<Settings> m_settings_used_for_ranges;
    ColorRange m_height_range;
    ColorRange m_width_range;
    ColorRange m_speed_range;
    ColorRange m_actual_speed_range;
    ColorRange m_fan_speed_range;
    ColorRange m_temperature_range;
    // ORCA: Add Pressure Advance visualization support
    ColorRange m_pressure_advance_range;
    // ORCA: Add Acceleration visualization support
    ColorRange m_acceleration_range;
    // ORCA: Add Jerk visualization support
    ColorRange m_jerk_range;
    ColorRange m_volumetric_rate_range;
    ColorRange m_actual_volumetric_rate_range;
    std::array<ColorRange, COLOR_RANGE_TYPES_COUNT> m_layer_time_range{
        ColorRange(EColorRangeType::Linear), ColorRange(EColorRangeType::Logarithmic)
    };
    Palette m_tool_colors;
    Palette m_color_print_colors;
    //
    // OpenGL shaders ids
    //
    unsigned int m_segments_shader_id{ 0 };
    unsigned int m_inner_core_depth_shader_id{ 0 };
    unsigned int m_fast_preview_shader_id{ 0 };
    // Interactive quick-preview: real triangle mesh, no raymarch (see
    // VanillaTube_Vertex_Shader). This is what GCodeViewer actually draws
    // while the camera is moving; m_fast_preview_shader_id above is now used
    // only by the debug wireframe overlay.
    unsigned int m_vanilla_tube_shader_id{ 0 };
    // Desktop debug overlays: live proxy VS + flat-colour FS, drawn as lines.
    unsigned int m_wireframe_conservative_shader_id{ 0 };
    unsigned int m_wireframe_bounding_shader_id{ 0 };
    unsigned int m_wireframe_vanilla_shader_id{ 0 };
    unsigned int m_options_shader_id{ 0 };
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    unsigned int m_cog_marker_shader_id{ 0 };
    unsigned int m_tool_marker_shader_id{ 0 };
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    //
    // Caches for OpenGL uniforms id for segments shader 
    //
    int m_uni_segments_view_matrix_id{ -1 };
    int m_uni_segments_projection_matrix_id{ -1 };
    int m_uni_segments_camera_position_id{ -1 };
    int m_uni_segments_positions_tex_id{ -1 };
    int m_uni_segments_height_width_angle_tex_id{ -1 };
    int m_uni_segments_colors_tex_id{ -1 };
    int m_uni_segments_color_order_tex_id{ -1 };
    int m_uni_segments_segment_index_tex_id{ -1 };
    int m_uni_segments_chunk_desc_tex_id{ -1 };
    int m_uni_segments_cap_radius_scale_id{ -1 };
    int m_uni_segments_cross_section_id{ -1 };
    int m_uni_segments_overlap_id{ -1 };
    int m_uni_segments_rect_chamfer_id{ -1 };
    int m_uni_segments_ambient_id{ -1 };
    int m_uni_segments_diffuse_id{ -1 };
    int m_uni_segments_specular_id{ -1 };
    int m_uni_segments_shininess_id{ -1 };
    int m_uni_segments_backlight_id{ -1 };
    int m_uni_segments_rim_id{ -1 };
    int m_uni_segments_window_reflection_id{ -1 };
    int m_uni_segments_screen_reflection_id{ -1 };
    int m_uni_segments_screen_reflection_strength_id{ -1 };
    int m_uni_segments_screen_reflection_max_distance_id{ -1 };
    int m_uni_segments_screen_reflection_top_normal_min_id{ -1 };
    int m_uni_segments_screen_reflection_min_height_id{ -1 };
    int m_uni_segments_screen_reflection_distance_falloff_power_id{ -1 };
    int m_uni_segments_surface_grain_id{ -1 };
    int m_uni_segments_surface_grain_scale_id{ -1 };
    int m_uni_segments_surface_grain_strength_id{ -1 };
    int m_uni_segments_weld_bead_ripples_id{ -1 };
    int m_uni_segments_lod_min_bead_px_id{ -1 };
    int m_uni_segments_debug_chunk_tint_id{ -1 };
    int m_uni_segments_debug_highlight_chunk_start_id{ -1 };
    int m_uni_segments_individual_edge_sdf_id{ -1 };
    int m_uni_segments_profile_mode_id{ -1 };
    int m_uni_segments_tight_proxy_id{ -1 };
    int m_uni_segments_px_per_mm_id{ -1 };
    int m_uni_segments_instance_offset_id{ -1 };
    int m_uni_segments_prev_depth_tex_id{ -1 };
    int m_uni_segments_use_depth_guard_id{ -1 };
    int m_uni_segments_inner_core_depth_tex_id{ -1 };
    int m_uni_segments_inner_core_color_tex_id{ -1 };
    int m_uni_segments_use_inner_core_depth_guard_id{ -1 };
    int m_uni_segments_inverse_view_matrix_id{ -1 };
    int m_uni_segments_inverse_projection_matrix_id{ -1 };
    int m_uni_segments_viewport_origin_id{ -1 };
    int m_uni_segments_fs_camera_position_id{ -1 };
    int m_uni_segments_ray_steps_id{ -1 };
    int m_uni_segments_fs_view_matrix_id{ -1 };
    int m_uni_segments_fs_projection_matrix_id{ -1 };
    // Uniforms for the conservative inner-diamond depth prepass.
    int m_uni_inner_core_depth_view_matrix_id{ -1 };
    int m_uni_inner_core_depth_projection_matrix_id{ -1 };
    int m_uni_inner_core_depth_positions_tex_id{ -1 };
    int m_uni_inner_core_depth_height_width_angle_tex_id{ -1 };
    int m_uni_inner_core_depth_colors_tex_id{ -1 };
    int m_uni_inner_core_depth_segment_index_tex_id{ -1 };
    int m_uni_inner_core_depth_instance_offset_id{ -1 };
    // Uniforms for the fast (unshaded-mesh-turned-shaded) interactive preview.
    int m_uni_fast_preview_view_matrix_id{ -1 };
    int m_uni_fast_preview_projection_matrix_id{ -1 };
    int m_uni_fast_preview_positions_tex_id{ -1 };
    int m_uni_fast_preview_height_width_angle_tex_id{ -1 };
    int m_uni_fast_preview_color_tex_id{ -1 };
    int m_uni_fast_preview_segment_index_tex_id{ -1 };
    int m_uni_fast_preview_instance_offset_id{ -1 };
    int m_uni_fast_preview_camera_position_id{ -1 };
    int m_uni_fast_preview_ambient_id{ -1 };
    int m_uni_fast_preview_diffuse_id{ -1 };
    int m_uni_fast_preview_specular_id{ -1 };
    int m_uni_fast_preview_shininess_id{ -1 };
    int m_uni_fast_preview_backlight_id{ -1 };
    // Uniforms for the interactive quick-preview (real mesh, no shrink/lit
    // constants -- lighting is baked into the shader, ported as-is).
    int m_uni_vanilla_tube_view_matrix_id{ -1 };
    int m_uni_vanilla_tube_projection_matrix_id{ -1 };
    int m_uni_vanilla_tube_camera_position_id{ -1 };
    int m_uni_vanilla_tube_positions_tex_id{ -1 };
    int m_uni_vanilla_tube_height_width_angle_tex_id{ -1 };
    int m_uni_vanilla_tube_color_tex_id{ -1 };
    int m_uni_vanilla_tube_segment_index_tex_id{ -1 };
    int m_uni_vanilla_tube_fast_ambient_id{ -1 };
    int m_uni_vanilla_tube_fast_diffuse_id{ -1 };
    int m_uni_vanilla_tube_fast_specular_id{ -1 };
    int m_uni_vanilla_tube_fast_shininess_id{ -1 };
    // Conservative / bounding / vanilla proxy wireframe overlays.
    int m_uni_wf_conserv_view_matrix_id{ -1 };
    int m_uni_wf_conserv_projection_matrix_id{ -1 };
    int m_uni_wf_conserv_positions_tex_id{ -1 };
    int m_uni_wf_conserv_height_width_angle_tex_id{ -1 };
    int m_uni_wf_conserv_segment_index_tex_id{ -1 };
    int m_uni_wf_conserv_instance_offset_id{ -1 };
    int m_uni_wf_conserv_color_id{ -1 };
    int m_uni_wf_bound_view_matrix_id{ -1 };
    int m_uni_wf_bound_projection_matrix_id{ -1 };
    int m_uni_wf_bound_camera_position_id{ -1 };
    int m_uni_wf_bound_positions_tex_id{ -1 };
    int m_uni_wf_bound_height_width_angle_tex_id{ -1 };
    int m_uni_wf_bound_colors_tex_id{ -1 };
    int m_uni_wf_bound_color_order_tex_id{ -1 };
    int m_uni_wf_bound_segment_index_tex_id{ -1 };
    int m_uni_wf_bound_chunk_desc_tex_id{ -1 };
    int m_uni_wf_bound_cross_section_id{ -1 };
    int m_uni_wf_bound_overlap_id{ -1 };
    int m_uni_wf_bound_tight_proxy_id{ -1 };
    int m_uni_wf_bound_individual_edge_sdf_id{ -1 };
    int m_uni_wf_bound_debug_highlight_chunk_start_id{ -1 };
    int m_uni_wf_bound_instance_offset_id{ -1 };
    int m_uni_wf_bound_color_id{ -1 };
    int m_uni_wf_vanilla_view_matrix_id{ -1 };
    int m_uni_wf_vanilla_projection_matrix_id{ -1 };
    int m_uni_wf_vanilla_positions_tex_id{ -1 };
    int m_uni_wf_vanilla_height_width_angle_tex_id{ -1 };
    int m_uni_wf_vanilla_color_tex_id{ -1 };
    int m_uni_wf_vanilla_segment_index_tex_id{ -1 };
    int m_uni_wf_vanilla_instance_offset_id{ -1 };
    int m_uni_wf_vanilla_color_id{ -1 };
    //
    // Caches for OpenGL uniforms id for options shader
    //
    int m_uni_options_view_matrix_id{ -1 };
    int m_uni_options_projection_matrix_id{ -1 };
    int m_uni_options_positions_tex_id{ -1 };
    int m_uni_options_height_width_angle_tex_id{ -1 };
    int m_uni_options_colors_tex_id{ -1 };
    int m_uni_options_segment_index_tex_id{ -1 };
    int m_uni_options_marker_absolute_mm_id{ -1 };
    int m_uni_options_marker_size_factor_id{ -1 };
    int m_uni_options_surface_grain_id{ -1 };
    int m_uni_options_surface_grain_scale_id{ -1 };
    int m_uni_options_surface_grain_strength_id{ -1 };
    int m_uni_options_ambient_id{ -1 };
    int m_uni_options_diffuse_id{ -1 };
    int m_uni_options_specular_id{ -1 };
    int m_uni_options_shininess_id{ -1 };
    int m_uni_options_backlight_id{ -1 };
    int m_uni_options_rim_id{ -1 };
    int m_uni_options_window_reflection_id{ -1 };
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    //
    // Caches for OpenGL uniforms id for cog marker shader 
    //
    int m_uni_cog_marker_world_center_position{ -1 };
    int m_uni_cog_marker_scale_factor{ -1 };
    int m_uni_cog_marker_view_matrix{ -1 };
    int m_uni_cog_marker_projection_matrix{ -1 };
    //
    // Caches for OpenGL uniforms id for tool marker shader 
    //
    int m_uni_tool_marker_world_origin{ -1 };
    int m_uni_tool_marker_scale_factor{ -1 };
    int m_uni_tool_marker_view_matrix{ -1 };
    int m_uni_tool_marker_projection_matrix{ -1 };
    int m_uni_tool_marker_color_base{ -1 };
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

#ifdef ENABLE_OPENGL_ES
    class TextureData
    {
    public:
        void init(size_t vertices_count);
        void set_positions(const std::vector<Vec3>& positions);
        void set_heights_widths_angles(const std::vector<Vec3>& heights_widths_angles);
        void set_colors(const std::vector<float>& colors);
        void set_enabled_segments(const std::vector<uint32_t>& enabled_segments);
        void set_enabled_options(const std::vector<uint32_t>& enabled_options);
        void reset();
        size_t get_count() const { return m_count; }
        std::pair<unsigned int, size_t> get_positions_tex_id(size_t id) const;
        std::pair<unsigned int, size_t> get_heights_widths_angles_tex_id(size_t id) const;
        std::pair<unsigned int, size_t> get_colors_tex_id(size_t id) const;
        std::pair<unsigned int, size_t> get_enabled_segments_tex_id(size_t id) const;
        std::pair<unsigned int, size_t> get_enabled_options_tex_id(size_t id) const;

        size_t get_enabled_segments_count() const;
        size_t get_enabled_options_count() const;

        size_t max_texture_capacity() const { return m_width * m_height; }
        size_t get_used_gpu_memory() const;

    private:
        //
        // Texture width
        //
        size_t m_width{ 0 };
        //
        // Texture height
        //
        size_t m_height{ 0 };
        //
        // Count of textures
        //
        size_t m_count{ 0 };
        //
        // Caches for size of data sent to gpu, in bytes
        //
        size_t m_positions_size{ 0 };
        size_t m_height_width_angle_size{ 0 };
        size_t m_colors_size{ 0 };
        size_t m_enabled_segments_size{ 0 };
        size_t m_enabled_options_size{ 0 };

        struct TexIds
        {
            //
            // OpenGL texture to store positions
            //
            std::pair<unsigned int, size_t> positions{ 0, 0 };
            //
            // OpenGL texture to store heights, widths and angles
            //
            std::pair<unsigned int, size_t> heights_widths_angles{ 0, 0 };
            //
            // OpenGL texture to store colors
            //
            std::pair<unsigned int, size_t> colors{ 0, 0 };
            //
            // OpenGL texture to store enabled segments
            //
            std::pair<unsigned int, size_t> enabled_segments{ 0, 0 };
            //
            // OpenGL texture to store enabled options
            //
            std::pair<unsigned int, size_t> enabled_options{ 0, 0 };
        };

        std::vector<TexIds> m_tex_ids;
    };

    TextureData m_texture_data;
#else
    //
    // OpenGL buffers to store positions
    //
    unsigned int m_positions_buf_id{ 0 };
    unsigned int m_positions_tex_id{ 0 };
    //
    // OpenGL buffers to store heights, widths and angles
    //
    unsigned int m_heights_widths_angles_buf_id{ 0 };
    unsigned int m_heights_widths_angles_tex_id{ 0 };
    //
    // OpenGL buffers to store colors
    //
    unsigned int m_colors_buf_id{ 0 };
    unsigned int m_colors_tex_id{ 0 };
    // First-seen G-code colour order, normalized to the 0..1 micrometre
    // overlap tie-break range. Kept separate from packed display colours.
    unsigned int m_color_order_buf_id{ 0 };
    unsigned int m_color_order_tex_id{ 0 };
    //
    // OpenGL buffers to store enabled segments
    //
    unsigned int m_enabled_segments_buf_id{ 0 };
    unsigned int m_enabled_segments_tex_id{ 0 };
    size_t m_enabled_segments_count{ 0 };
    // Exact pre-raymarch segment stream: one uint32 edge-start index per
    // visible physical move. The interactive preview deliberately keeps this
    // separate from the SDF chunk/tight-proxy streams so its geometry and
    // joins match stock libvgcode.
    unsigned int m_vanilla_segments_buf_id{ 0 };
    unsigned int m_vanilla_segments_tex_id{ 0 };
    size_t m_vanilla_segments_count{ 0 };
    //
    // OpenGL buffers to store per-chunk descriptors (AABB, pruning radius,
    // span-clip planes) precomputed on the CPU in update_enabled_entities —
    // 4 RGBA32F texels per enabled chunk, indexed by gl_InstanceID. Replaces
    // the per-vertex recomputation loops the vertex shader used to run.
    //
    unsigned int m_chunk_desc_buf_id{ 0 };
    unsigned int m_chunk_desc_tex_id{ 0 };
    // Tight edge-proxy stream, used when requested by
    // ExtrusionRenderSettings::tight_proxy. It reuses each parent chunk's
    // index/descriptor so the fragment shader evaluates its full SDF union.
    unsigned int m_tight_proxy_buf_id{ 0 };
    unsigned int m_tight_proxy_tex_id{ 0 };
    unsigned int m_tight_proxy_desc_buf_id{ 0 };
    unsigned int m_tight_proxy_desc_tex_id{ 0 };
    size_t m_tight_proxy_count{ 0 };
    std::vector<size_t> m_tight_proxy_bucket_offsets;
    //
    // Depth-guard: enabled chunks are sorted top-down (by AABB top Z) in
    // update_enabled_entities so render_segments can draw them in fixed-size
    // buckets, nearest-first, snapshotting the depth buffer between buckets.
    // Each bucket's fragment shader can then discard fragments that cannot
    // possibly beat the already-resolved nearer buckets before paying for
    // the raymarch. See NOTES.md "Performance".
    //
    unsigned int m_depth_guard_snapshot_tex_id{ 0 };
    int m_depth_guard_snapshot_w{ 0 };
    int m_depth_guard_snapshot_h{ 0 };
    // Snapshot of the global inner diamond tubes. It stays fixed while the
    // detailed passes replace the main depth buffer with real SDF surfaces.
    // SSR additionally attaches a flat extrusion-colour texture to this FBO.
    // Rendered into its own FBO (m_inner_core_depth_fbo_id), never the
    // shared scene depth buffer: the diamond is deliberately oversized
    // relative to the true bead (see InnerCoreDepth_Vertex_Shader), so its
    // depth is only a safe *advisory* hint for the segments shader's own
    // texelFetch-based known_depth check, never a hard GL depth-test input
    // for the detailed SDF pass that follows.
    unsigned int m_inner_core_depth_fbo_id{ 0 };
    unsigned int m_inner_core_depth_snapshot_tex_id{ 0 };
    unsigned int m_inner_core_color_snapshot_tex_id{ 0 };
    int m_inner_core_depth_snapshot_w{ 0 };
    int m_inner_core_depth_snapshot_h{ 0 };
    //
    // OpenGL buffers to store enabled options
    //
    unsigned int m_enabled_options_buf_id{ 0 };
    unsigned int m_enabled_options_tex_id{ 0 };
    size_t m_enabled_options_count{ 0 };
    //
    // Caches for size of data sent to gpu, in bytes
    //
    size_t m_positions_tex_size{ 0 };
    size_t m_height_width_angle_tex_size{ 0 };
    size_t m_colors_tex_size{ 0 };
    size_t m_color_order_tex_size{ 0 };
    size_t m_enabled_segments_tex_size{ 0 };
    size_t m_vanilla_segments_tex_size{ 0 };
    size_t m_enabled_options_tex_size{ 0 };
    size_t m_chunk_desc_tex_size{ 0 };
    size_t m_tight_proxy_tex_size{ 0 };
    size_t m_tight_proxy_desc_tex_size{ 0 };
#endif // ENABLE_OPENGL_ES

    bool m_frame_profiling_enabled{ false };
    int m_fragment_profile_mode{ 0 };
    FrameRenderProfile m_last_frame_profile;
#ifndef ENABLE_OPENGL_ES
    // GPU timer queries are created only for the explicit offline profiler.
    // Keeping them out of the regular render path lets the detailed report
    // time every bucket without serializing the GPU between draws.
    bool m_frame_profile_uses_gpu_timers{ false };
    unsigned int m_frame_profile_inner_core_query{ 0 };
    unsigned int m_frame_profile_options_query{ 0 };
    std::vector<unsigned int> m_frame_profile_group_queries;
    std::vector<unsigned int> m_frame_profile_queries;
#endif // ENABLE_OPENGL_ES

    void update_view_full_range();
    void update_color_ranges();
    void update_heights_widths();
    Color get_marker_color(const PathVertex& vertex) const;
    ProgressiveRenderResult render_segments(const Mat4x4& view_matrix, const Mat4x4& projection_matrix,
                                            const Vec3& camera_position, size_t offset, size_t max_instances);
#ifndef ENABLE_OPENGL_ES
    void render_segments_fast_preview(const Mat4x4& view_matrix, const Mat4x4& projection_matrix, const Vec3& camera_position);
    void render_proxy_wireframe_overlays(const Mat4x4& view_matrix, const Mat4x4& projection_matrix,
                                         const Vec3& camera_position, bool use_tight_proxy);
#endif // ENABLE_OPENGL_ES
    void render_options(const Mat4x4& view_matrix, const Mat4x4& projection_matrix);
    void resolve_frame_profile_queries();
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    void render_cog_marker(const Mat4x4& view_matrix, const Mat4x4& projection_matrix);
    void render_tool_marker(const Mat4x4& view_matrix, const Mat4x4& projection_matrix);
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
};

} // namespace libvgcode

#endif // VGCODE_VIEWERIMPL_HPP
