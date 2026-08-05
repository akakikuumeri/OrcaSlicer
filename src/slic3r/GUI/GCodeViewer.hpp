#ifndef slic3r_GCodeViewer_hpp_
#define slic3r_GCodeViewer_hpp_

#include "3DScene.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCode/ThumbnailData.hpp"
#include "IMSlider.hpp"
#include "GLModel.hpp"
#include "I18N.hpp"

#include <boost/iostreams/device/mapped_file.hpp>

#include "LibVGCode/LibVGCodeWrapper.hpp"
// needed for tech VGCODE_ENABLE_COG_AND_TOOL_MARKERS
#include <libvgcode/include/Types.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <float.h>
#include <set>
#include <unordered_set>

namespace Slic3r {

class Print;
class TriangleMesh;
class PresetBundle;

namespace GUI {

class PartPlateList;
class OpenGLManager;

static const float GCODE_VIEWER_SLIDER_SCALE = 0.6f;
static const float SLIDER_DEFAULT_RIGHT_MARGIN  = 10.0f;
static const float SLIDER_DEFAULT_BOTTOM_MARGIN = 10.0f;
// ORCA: match right margin to the vertical slider window width to prevent overlap.
static inline const float SLIDER_RIGHT_MARGIN = IMSlider::vertical_slider_window_width();
static const float SLIDER_BOTTOM_MARGIN = 64.0f;
class GCodeViewer
{
public:
    enum class EViewType : unsigned char;
    struct SequentialView
    {
#if ENABLE_ACTUAL_SPEED_DEBUG
        struct ActualSpeedImguiWidget
        {
            std::pair<float, float> y_range = { 0.0f, 0.0f };
            std::vector<std::pair<float, ColorRGBA>> levels;
            struct Item
            {
              float pos{ 0.0f };
              float speed{ 0.0f };
              bool internal{ false };
            };
            std::vector<Item> data;
            int plot(const char* label, const std::array<float, 2>& frame_size = { 0.0f, 0.0f });
        };
#endif // ENABLE_ACTUAL_SPEED_DEBUG

        class Marker
        {
            GLModel m_model;
            Vec3f m_world_position;
            // for seams, the position of the marker is on the last endpoint of the toolpath containing it
            // the offset is used to show the correct value of tool position in the "ToolPosition" window
            // see implementation of render() method
            Vec3f m_world_offset;
            float m_z_offset{ 0.0f };
            // z offset of the model
            float m_model_z_offset{ 0.5f };
            bool m_visible{ true };
            bool m_is_dark = false;
            bool m_fixed_screen_size{ false };
            float m_scale_factor{ 1.0f };
#if ENABLE_ACTUAL_SPEED_DEBUG
            ActualSpeedImguiWidget m_actual_speed_imgui_widget;
#endif // ENABLE_ACTUAL_SPEED_DEBUG

        public:
            float m_scale = 1.0f;

            void init(std::string filename);

            const BoundingBoxf3& get_bounding_box() const { return m_model.get_bounding_box(); }

            void set_world_position(const Vec3f& position) { m_world_position = position; }
            void set_world_offset(const Vec3f& offset) { m_world_offset = offset; }
            void set_z_offset(float z_offset) { m_z_offset = z_offset; }

#if ENABLE_ACTUAL_SPEED_DEBUG
            void set_actual_speed_y_range(const std::pair<float, float>& y_range) {
                m_actual_speed_imgui_widget.y_range = y_range;
            }
            void set_actual_speed_levels(const std::vector<std::pair<float, ColorRGBA>>& levels) {
                m_actual_speed_imgui_widget.levels = levels;
            }
            void set_actual_speed_data(const std::vector<ActualSpeedImguiWidget::Item>& data) {
                m_actual_speed_imgui_widget.data = data;
            }
#endif // ENABLE_ACTUAL_SPEED_DEBUG

            bool is_visible() const { return m_visible; }
            void set_visible(bool visible) { m_visible = visible; }

            void render(int canvas_width, int canvas_height, const libvgcode::EViewType& view_type);
            void render_position_window(const libvgcode::Viewer* viewer, int canvas_width, int canvas_height, const libvgcode::EViewType& view_type);
            void on_change_color_mode(bool is_dark) { m_is_dark = is_dark; }
        };

        class GCodeWindow
        {
            struct Line
            {
                std::string command;
                std::string parameters;
                std::string comment;
            };
            bool m_is_dark = false;
            uint64_t m_selected_line_id{ 0 };
            size_t m_last_lines_size{ 0 };
            std::string m_filename;
            boost::iostreams::mapped_file_source m_file;
            // map for accessing data in file by line number
            std::vector<size_t> m_lines_ends;
            // current visible lines
            std::vector<Line> m_lines;

        public:
            float m_scale = 1.0f;
            GCodeWindow() = default;
            ~GCodeWindow() { stop_mapping_file(); }
            void load_gcode(const std::string& filename, const std::vector<size_t> &lines_ends);
            void reset() {
                stop_mapping_file();
                m_lines_ends.clear();
                m_lines_ends.shrink_to_fit();
                m_lines.clear();
                m_lines.shrink_to_fit();
                m_filename.clear();
                m_filename.shrink_to_fit();
            }

            //BBS: GUI refactor: add canvas size
            //void render(float top, float bottom, uint64_t curr_line_id) const;
            void render(float top, float bottom, float right, uint64_t curr_line_id) const;
            void on_change_color_mode(bool is_dark) { m_is_dark = is_dark; }

            void stop_mapping_file();
        };

        Marker marker;
        GCodeWindow gcode_window;
        float m_scale = 1.0;
        bool m_show_marker = false;
        void render(const bool has_render_path, float legend_height, const libvgcode::Viewer* viewer, uint32_t gcode_id, int canvas_width, int canvas_height, int right_margin, const libvgcode::EViewType& view_type);
    };
    struct ExtruderFilament
    {
        std::string   type;
        std::string   hex_color;
        unsigned char filament_id;
        bool is_support_filament;
    };
    // helper to render shells
    struct Shells
    {
        GLVolumeCollection volumes;
        bool               visible{false};
        // BBS: always load shell when preview
        int  print_id{-1};
        int  print_modify_count{-1};
        bool previewing{false};
    };
    //BBS
    ConflictResultOpt m_conflict_result;
    GCodeCheckResult  m_gcode_check_result;
    FilamentPrintableResult filament_printable_reuslt;
    Shells            m_shells;

private:
    std::vector<int> m_plater_extruder;
    bool m_gl_data_initialized{ false };
    unsigned int m_last_result_id{ 0 };
    //BBS: save m_gcode_result as well
    const GCodeProcessorResult* m_gcode_result;
    std::array<unsigned int, static_cast<size_t>(EMoveType::Count)> m_move_type_counts{};
    std::array<std::array<float, static_cast<size_t>(PrintEstimatedStatistics::ETimeMode::Count)>, static_cast<size_t>(EMoveType::Count)> m_move_type_times{};
    std::array<float, static_cast<size_t>(EMoveType::Count)> m_move_type_distances{};
    //BBS: add only gcode mode
    bool m_only_gcode_in_preview {false};

    //BBS: extruder dispensing filament
    std::vector<ExtruderFilament> m_left_extruder_filament;
    std::vector<ExtruderFilament> m_right_extruder_filament;
    size_t m_nozzle_nums;

    // bounding box of toolpaths
    BoundingBoxf3 m_paths_bounding_box;
    // bounding box of toolpaths + marker tools
    BoundingBoxf3 m_max_bounding_box;
    //BBS: add shell bounding box
    BoundingBoxf3 m_shell_bounding_box;
    float m_max_print_height{ 0.0f };
    float m_z_offset{ 0.0f };

    ConfigOptionMode m_user_mode;
    bool m_fold = {false};
    // Legend disclosure state owned here — ImGui TreeNode open flags flip twice
    // under Preview's mouse-event render + dirty extra frame, so the triangle
    // snaps shut after one frame.
    bool m_legend_shading_open{ false };
    bool m_legend_chunking_open{ false };

    size_t m_extruders_count;
    std::vector<float> m_filament_diameters;
    std::vector<float> m_filament_densities;
    SequentialView m_sequential_view;
    IMSlider* m_moves_slider;
    IMSlider* m_layers_slider;
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    // whether or not to render the cog model with fixed screen size
    bool m_cog_marker_fixed_screen_size{ true };
    float m_cog_marker_size{ 1.0f };
    bool m_tool_marker_fixed_screen_size{ false };
    float m_tool_marker_size{ 1.0f };
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

    /*BBS GUI refactor, store displayed items in color scheme combobox */
    std::vector<libvgcode::EViewType> view_type_items;
    std::vector<std::string> view_type_items_str;
    int       m_view_type_sel = 0;
    int       m_last_extruder_count_default_applied{0};  // 0=unset, 1=single, 2+=multi
    std::vector<EMoveType> options_items;

    bool m_legend_visible{ true };
    bool m_legend_enabled{ true };

    float m_legend_height;
    PrintEstimatedStatistics m_print_statistics;
    std::array<float, 2> m_detected_point_sizes = { 0.0f, 0.0f };
    GCodeProcessorResult::SettingsIds m_settings_ids;

    std::vector<CustomGCode::Item> m_custom_gcode_per_print_z;

    bool m_contained_in_bed{ true };
mutable bool m_no_render_path { false };
    bool m_is_dark = false;

    libvgcode::Viewer m_viewer;
    bool m_loaded_as_preview{ false };

    // Backing store for a full-quality (raymarched) toolpath frame that is
    // rendered in the background while the camera is moving, so it can be
    // presented the instant it is ready without ever having blocked a frame.
    // See render_interactive_toolpaths().
    struct InteractivePreview
    {
        unsigned int framebuffer{ 0 };
        unsigned int color_texture{ 0 };
        unsigned int depth_texture{ 0 };
        int width{ 0 };
        int height{ 0 };
        // Apple Retina first-pass cache. It reaches a detailed raymarched
        // image quickly while the full-resolution cache above continues from
        // a clean bed/depth buffer in the background.
        unsigned int coarse_framebuffer{ 0 };
        unsigned int coarse_color_texture{ 0 };
        unsigned int coarse_depth_texture{ 0 };
        int coarse_width{ 0 };
        int coarse_height{ 0 };
        bool coarse_ready{ false };
        std::array<float, 32> coarse_camera{};
        libvgcode::Interval coarse_visible_range{ size_t(-1), size_t(-1) };
        libvgcode::EViewType coarse_view_type{ libvgcode::EViewType::FeatureType };
        libvgcode::ExtrusionRenderSettings coarse_settings{};
        size_t coarse_content_serial{ 0 };
        // GLsync for the detailed render currently in flight, or nullptr.
        // Stored as void* so this header does not need a GL types include.
        void* fence{ nullptr };
        bool has_camera{ false };
        std::array<float, 32> camera{};       // latest camera observed by the scheduler
        std::array<float, 32> settled_camera{}; // camera stored in the settled FBO
        std::array<float, 32> pending_camera{}; // camera the in-flight render targets
        // Content serial the in-flight background render was started with.
        // Presenting must refuse a fence if the serial moved (e.g. debug toggle).
        size_t pending_content_serial{ 0 };
        libvgcode::Interval pending_visible_range{ size_t(-1), size_t(-1) };
        libvgcode::EViewType pending_view_type{ libvgcode::EViewType::FeatureType };
        libvgcode::ExtrusionRenderSettings pending_settings{};
        bool pending_stale{ false };
        bool pending_complete{ false };
        bool pending_coarse{ false };
        // The detailed SDF frame is accumulated exactly into the settled FBO
        // over bounded draws. This keeps Apple GL from queuing one long draw
        // ahead of every later UI paint.
        bool progressive_active{ false };
        bool progressive_coarse{ false };
        // True after at least one full-resolution SDF batch has completed.
        // Present the mixed detailed/fast cache immediately instead of hiding
        // all raytracing until the final batch.
        bool progressive_full_ready{ false };
        size_t progressive_offset{ 0 };
        // Apple adapts the amount of geometry submitted between UI paints.
        // Coarse and Retina passes have different fragment costs, so retain
        // an independently learned batch size for each.
        size_t coarse_batch_size{ 2048 };
        size_t full_batch_size{ 2048 };
        size_t pending_batch_size{ 0 };
        std::chrono::steady_clock::time_point batch_submitted{};
        bool has_settled_frame{ false };
        bool fading{ false };
        std::chrono::steady_clock::time_point last_change{};
        std::chrono::steady_clock::time_point fade_started{};
        bool has_observed_content{ false };
        libvgcode::Interval observed_visible_range{ size_t(-1), size_t(-1) };
        libvgcode::EViewType observed_view_type{ libvgcode::EViewType::FeatureType };
        libvgcode::ExtrusionRenderSettings observed_settings{};
        size_t observed_content_serial{ 0 };
        // True once a full-quality frame has been shown for the camera in
        // `camera` with no movement since. Cleared as soon as the camera
        // moves; prevents re-triggering a redundant background render every
        // frame while genuinely idle.
        bool settled_shown{ false };
        // Idle paints blit this cached bed+toolpath frame instead of
        // re-raymarching. Invalid when settled_shown is false or the keys below differ.
        libvgcode::Interval settled_visible_range{ size_t(-1), size_t(-1) };
        libvgcode::EViewType settled_view_type{ libvgcode::EViewType::FeatureType };
        libvgcode::ExtrusionRenderSettings settled_settings{};
        size_t settled_content_serial{ 0 };
    };
    InteractivePreview m_interactive_preview;
    // When a cached full-quality frame is presented, SSAO must sample this
    // FBO depth texture instead of the window depth left by the fast frame.
    unsigned int m_toolpath_ssao_depth_texture_this_frame{ 0 };
    // Fast and cross-fade frames intentionally skip the expensive full-screen
    // SSAO/reflection pass; it resumes once the detailed frame is settled.
    bool m_toolpath_fast_frame_this_frame{ false };
    // Bumped when toolpath pixels change for reasons other than the camera
    // (settings, reload). Forces the idle blit cache to rebuild.
    size_t m_toolpath_content_serial{ 0 };
    // Opt-in visual aid for the desktop tight-proxy renderer. It selects the
    // edge under the mouse, outlines its physical proxy, and asks libvgcode
    // for the actual parent SDF chunk instead of reimplementing chunking here.
    struct TightProxyDebug
    {
        bool enabled{ false };
        size_t source_edge_id{ size_t(-1) };
        size_t edge_id{ size_t(-1) };
        size_t edge_end_id{ size_t(-1) };
        Vec2d last_mouse{ DBL_MAX, DBL_MAX };
        libvgcode::Interval last_visible_range{ size_t(-1), size_t(-1) };
        float pick_distance_px{ 0.0f };
        float bead_width_mm{ 0.0f };
        float bead_height_mm{ 0.0f };
        float proxy_width_mm{ 0.0f };
        float proxy_height_mm{ 0.0f };
        float proxy_end_pad_mm{ 0.0f };
        float proxy_half_length_mm{ 0.0f };
        bool has_chunk{ false };
        libvgcode::ExtrusionChunkDebugInfo chunk;
        GLModel model;
    };
    TightProxyDebug m_tight_proxy_debug;

public:
    GCodeViewer();
    ~GCodeViewer();

    void on_change_color_mode(bool is_dark);
    float m_scale = 1.0;
    void set_scale(float scale = 1.0);
    void init(ConfigOptionMode mode, Slic3r::PresetBundle* preset_bundle);
    void update_by_mode(ConfigOptionMode mode);

    // extract rendering data from the given parameters
    //BBS: add only gcode mode
    void load_as_gcode(const GCodeProcessorResult& gcode_result, const Print& print, const std::vector<std::string>& str_tool_colors,
        const std::vector<std::string>& str_color_print_colors, const BuildVolume& build_volume,
        const std::vector<BoundingBoxf3>& exclude_bounding_box, ConfigOptionMode mode, bool only_gcode = false);
    void load_as_preview(libvgcode::GCodeInputData&& data);
    void update_shells_color_by_extruder(const DynamicPrintConfig* config);
    void set_shell_transparency(float alpha = 0.15f);

    void reset();
    //BBS: always load shell at preview
    void reset_shell();
    void load_shells(const Print& print, bool initialized, bool force_previewing = false);
    void set_shells_on_preview(bool is_previewing) { m_shells.previewing = is_previewing; }
    //BBS: add all plates filament statistics
    void render_all_plates_stats(const std::vector<const GCodeProcessorResult*>& gcode_result_list, bool show = true) const;
    //BBS: GUI refactor: add canvas width and height
    void render(int canvas_width, int canvas_height, int right_margin);
    // Split so the canvas can run toolpath SSAO after 3D content and before ImGui.
    // Applying AO after the legend darkened UI panels from stale depth (flickering veils).
    void render_extrusion_geometry(int canvas_width, int canvas_height);
    void render_overlay_ui(int canvas_width, int canvas_height, int right_margin);
    unsigned int get_toolpath_ssao_depth_texture_this_frame() const { return m_toolpath_ssao_depth_texture_this_frame; }
    //BBS
    // void _render_calibration_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params, PartPlateList& partplate_list, OpenGLManager& opengl_manager);
    // void _render_calibration_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params, PartPlateList& partplate_list, OpenGLManager& opengl_manager);
    // void render_calibration_thumbnail(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params, PartPlateList& partplate_list, OpenGLManager& opengl_manager);
    bool has_data() const { return !m_viewer.get_extrusion_roles().empty(); }
    bool can_export_toolpaths() const;
    std::vector<int> get_plater_extruder();

    const float                get_max_print_height() const { return m_max_print_height; }
    const BoundingBoxf3& get_paths_bounding_box() const { return m_paths_bounding_box; }
    const BoundingBoxf3& get_max_bounding_box() const { return m_max_bounding_box; }
    const BoundingBoxf3& get_shell_bounding_box() const { return m_shell_bounding_box; }
    std::vector<double> get_layers_zs() const {
        const std::vector<float> zs = m_viewer.get_layers_zs();
        std::vector<double> ret;
        std::transform(zs.begin(), zs.end(), std::back_inserter(ret), [](float z) { return static_cast<double>(z); });
        return ret;
    }
    std::vector<float> get_layers_times() const { return m_viewer.get_layers_estimated_times(); }

    const std::array<size_t,2> &get_layers_z_range() const { return m_viewer.get_layers_view_range(); }

    const SequentialView& get_sequential_view() const { return m_sequential_view; }
    void update_sequential_view_current(unsigned int first, unsigned int last);

    /* BBS IMSlider */
    IMSlider *get_moves_slider() { return m_moves_slider; }
    IMSlider *get_layers_slider() { return m_layers_slider; }
    void enable_moves_slider(bool enable) const;
    void update_moves_slider(bool set_to_max = false);
    void update_layers_slider_mode();

    const libvgcode::Interval& get_gcode_view_full_range() const { return m_viewer.get_view_full_range(); }
    const libvgcode::Interval& get_gcode_view_enabled_range() const { return m_viewer.get_view_enabled_range(); }
    const libvgcode::Interval& get_gcode_view_visible_range() const { return m_viewer.get_view_visible_range(); }
    const libvgcode::PathVertex& get_gcode_vertex_at(size_t id) const { return m_viewer.get_vertex_at(id); }

    bool is_contained_in_bed() const { return m_contained_in_bed; }
    //BBS: add only gcode mode
    bool is_only_gcode_in_preview() const { return m_only_gcode_in_preview; }

    void set_view_type(libvgcode::EViewType type) {
        m_viewer.set_view_type(type);
    }
    void reset_visible(libvgcode::EViewType type) {
        if (type == libvgcode::EViewType::FeatureType) {
            auto roles = m_viewer.get_extrusion_roles();
            for (size_t i = 0; i < roles.size(); ++i) {
                auto role = roles[i];
                if (!m_viewer.is_extrusion_role_visible(role)) {
                    m_viewer.toggle_extrusion_role_visibility(role);
                }
            }
        }
    }

    libvgcode::EViewType get_view_type() const { return m_viewer.get_view_type(); }
    const libvgcode::ExtrusionRenderSettings& get_extrusion_render_settings() const { return m_viewer.get_extrusion_render_settings(); }
    bool should_render_toolpath_post_process() const { return !m_toolpath_fast_frame_this_frame; }

    void set_layers_z_range(const std::array<unsigned int, 2>& layers_z_range);

    bool is_legend_shown() const { return m_legend_visible && m_legend_enabled; }
    void show_legend(bool show) { m_legend_visible = show; }
    void enable_legend(bool enable) { m_legend_enabled = enable; }
    float get_legend_height() { return m_legend_height; }

    void export_toolpaths_to_obj(const char* filename) const;

    size_t get_extruders_count() { return m_extruders_count; }
    void push_combo_style();
    void pop_combo_style();

    void invalidate_legend() { /*TODO: m_legend_resizer.reset();*/ }

#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    float get_cog_marker_scale_factor() const { return m_viewer.get_cog_marker_scale_factor(); }
    void set_cog_marker_scale_factor(float factor) { return m_viewer.set_cog_marker_scale_factor(factor); }
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS

private:
    //BBS: always load shell at preview
    //void load_shells(const Print& print);
    void render_toolpaths();
    // Cheap unshaded-mesh preview of the toolpaths (see libvgcode
    // Viewer::render_fast_preview): no SDF raymarch, safe to call every frame.
    void render_toolpaths_fast_preview();
    void render_interactive_toolpaths(int canvas_width, int canvas_height);
    void render_tight_proxy_debug();
    void render_shells(int canvas_width, int canvas_height);

    //BBS: GUI refactor: add canvas size
    void render_legend(float &legend_height, int canvas_width, int canvas_height, int right_margin);
    void render_legend_color_arr_recommen(float window_padding);
    void render_slider(int canvas_width, int canvas_height);
};

} // namespace GUI
} // namespace Slic3r

#endif // slic3r_GCodeViewer_hpp_
