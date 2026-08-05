///|/ Copyright (c) Prusa Research 2023 Enrico Turri @enricoturri1966, Pavel Mikuš @Godrak
///|/
///|/ libvgcode is released under the terms of the AGPLv3 or higher
///|/
#ifndef VGCODE_TYPES_HPP
#define VGCODE_TYPES_HPP

#define VGCODE_ENABLE_COG_AND_TOOL_MARKERS 0

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace libvgcode {

static constexpr float PI = 3.141592f;

//
// Predefined values for the radius, in mm, of the cylinders used to render the travel moves.
//
static constexpr float DEFAULT_TRAVELS_RADIUS_MM = 0.1f;
static constexpr float MIN_TRAVELS_RADIUS_MM = 0.05f;
static constexpr float MAX_TRAVELS_RADIUS_MM = 1.0f;

//
// Predefined values for the radius, in mm, of the cylinders used to render the wipe moves.
//
static constexpr float DEFAULT_WIPES_RADIUS_MM = 0.1f;
static constexpr float MIN_WIPES_RADIUS_MM = 0.05f;
static constexpr float MAX_WIPES_RADIUS_MM = 1.0f;

//
// Vector in 3 dimensions
// [0] -> x
// [1] -> y
// [2] -> z
// Used for positions, displacements and so on.
//
using Vec3 = std::array<float, 3>;

//
// 4x4 square matrix with elements in column-major order:
// | a[0] a[4] a[8]  a[12] |
// | a[1] a[5] a[9]  a[13] |
// | a[2] a[6] a[10] a[14] |
// | a[3] a[7] a[11] a[15] |
//
using Mat4x4 = std::array<float, 16>;

//
// RGB color
// [0] -> red
// [1] -> green
// [2] -> blue
//
using Color = std::array<uint8_t, 3>;

//
// Color palette
//
using Palette = std::vector<Color>;

//
// Cross-section profile for extrusion SDF rendering.
// Oval ≈ world-fixed ellipsoid; Squeeze ≈ stadium of revolution (pill);
// Rectangle ≈ solid of revolution of a rectangle with optional 45° rim chamfer.
//
enum class EExtrusionCrossSection : uint8_t
{
    Oval = 0,
    Squeeze = 1,
    Rectangle = 2,
};

// How overlapping extrusion colours resolve their otherwise equal depth.
enum class EExtrusionOverlap : uint8_t
{
    Dither = 0,
    LightOnTop = 1,
    NewOnTop = 2,
};

//
// Toolpath extrusion rendering appearance (preview).
// Polyline chunks raymarched as unified SDF unions (default 8 vertices,
// shader cap 24 vertices per chunk).
//
struct ExtrusionRenderSettings
{
    // Maps to SDF raymarch step budget (higher = smoother silhouette, more GPU).
    int   raymarch_steps{ 16 };
    // Max vertices per polyline chunk (1 or 2 = one edge, since a chunk always
    // holds at least one edge; 24 = shader hard cap). Eight keeps the parent
    // SDF small enough for the common dense-preview case without increasing
    // visible seam risk; adjacent chunks retain overlapping edge context.
    // Changing this rebuilds the GPU chunk list (cheap CPU pass, not every frame).
    int   max_chunk_vertices{ 8 };
    float cap_radius_scale{ 1.0f }; // AABB raymarch padding only; does not change bead width.
    EExtrusionCrossSection cross_section{ EExtrusionCrossSection::Squeeze };
    // Tie-break coincident differently-coloured beads without separating equal-colour chunks.
    EExtrusionOverlap overlap{ EExtrusionOverlap::LightOnTop };
    // Rectangle only: 0 = sharp rim, 1 = max 45° rim chamfer (fraction of min half-extent).
    float rect_chamfer{ 0.35f };
    // Phong terms (tuned for matte filament look)
    float ambient{ 0.15f };
    float diffuse{ 0.65f };
    float specular{ 0.3f };
    float shininess{ 110.0f };
    // Extra fill light from below / behind (0 = off)
    float backlight{ 0.35f };
    // Fresnel-ish rim / edge light (0 = off)
    float rim{ 0.35f };
    // Realistic View-style circular window / porthole reflection highlight
    bool  window_reflection{ true };
    // Reserved settings kept for binary/source compatibility with preview
    // builds that experimented with screen-space reflections. The app no
    // longer exposes or renders that effect.
    bool  screen_space_reflection{ false };
    float screen_space_reflection_strength{ 0.22f };
    float screen_space_reflection_max_distance_mm{ 6.0f };
    float screen_space_reflection_distance_falloff_power{ 2.0f };
    float screen_space_reflection_top_normal_min{ 0.72f };
    float screen_space_reflection_min_height_mm{ 0.12f };
    // Reserved settings kept for binary/source compatibility with preview
    // builds that experimented with screen-space contact shadows. The app no
    // longer exposes or renders that effect.
    bool  screen_space_contact_shadows{ false };
    float screen_space_contact_shadow_strength{ 0.45f };
    float screen_space_contact_shadow_max_distance_mm{ 6.0f };
    float screen_space_contact_shadow_softness_mm{ 0.35f };
    float screen_space_contact_shadow_distance_falloff_power{ 2.0f };
    // World-space micro-bump shading for the detailed SDF preview. This is a
    // normal-map style effect: it deliberately does not move the raymarched
    // zero surface, depth, or silhouette. Scale is the dominant bump diameter
    // and strength is its height in millimetres.
    bool  surface_grain{ true };
    float surface_grain_scale_mm{ 0.014f };
    float surface_grain_strength{ 0.0025f };
    // Experimental and intentionally disabled: replacing the bead with a row
    // of overlapping SDF pucks is costly. Keep bead geometry continuous; a
    // future shading pass should model this aesthetic as displacement/bump.
    bool  weld_bead_ripples{ false };
    // Fast/interactive preview (vanilla tube mesh) Phong terms - independent
    // of the raymarch terms above. Tuned via a coordinate-descent search
    // (tests/libvgcode --shading-match) to look as close as this low-poly
    // mesh can get to the raymarch defaults' brightness/gloss; the mesh's
    // narrower Squeeze-less silhouette and per-vertex (Gouraud) shading mean
    // it cannot fully match regardless of these scalars.
    float fast_ambient{ 0.45f };
    float fast_diffuse{ 0.6f };
    float fast_specular{ 0.6f };
    float fast_shininess{ 20.0f };
    // Screen-space LOD: when estimated bead width in pixels is below this, use a
    // cheaper raymarch (fewer steps). 0 = disabled. Does not drop shading.
    float lod_min_bead_px{ 0.0f };
    // Screen-space ambient occlusion (preview post-process).
    // Two-scale AO: tight bead grooves plus broader cavity/panel shading.
    bool  ssao_enabled{ false };
    float ssao_intensity{ 0.65f };   // shared darkening amount
    float ssao_radius_mm{ 1.50f };   // groove sample radius in world mm
    float ssao_bias_mm{ 0.05f };     // ignore depth diffs smaller than this (flat noise)
    float ssao_max_depth_mm{ 2.00f }; // ignore diffs larger than this (other surfaces)
    float ssao_groove_strength{ 1.0f };
    float ssao_panel_radius_mm{ 12.0f };
    float ssao_panel_max_depth_mm{ 12.0f };
    float ssao_panel_strength{ 0.75f };
    float ssao_blur_sharpness{ 4.0f };
    // Disabled until the preview has a reliable plate-only mask. Retaining the
    // field preserves the renderer settings ABI and makes old saved values
    // harmless.
    float ssao_bed_contact_strength{ 0.0f };
    // Vanilla Realistic View SSAO parameters. They map directly to ssao.fs so
    // artists can tune the preview look without editing GLSL.
    float realistic_ssao_radius_min_px{ 2.0f };
    float realistic_ssao_radius_max_px{ 4.0f };
    float realistic_ssao_depth_threshold_min{ 0.008f };
    float realistic_ssao_depth_threshold_max{ 0.040f };
    float realistic_ssao_intensity{ 0.60f };
    float realistic_ssao_falloff_power{ 2.0f };
    float realistic_ssao_normal_min{ 0.75f };
    float realistic_ssao_normal_max{ 0.95f };
    float realistic_ssao_normal_rejection{ 0.60f };
    float realistic_ssao_side_floor{ 0.55f };
    float realistic_ssao_up_floor{ 0.85f };
    float realistic_ssao_up_brightness_boost{ 0.15f };
    // Debug: darken every second parent polyline chunk so chunk boundaries
    // (and the effect of Max chunk vertices) are visible on screen. Tight
    // proxies belonging to one parent receive the same tint.
    bool  debug_chunk_tint{ false };
    // Desktop-only tight edge proxies. They rasterize a small oriented box per
    // edge but evaluate their parent polyline SDF, preserving seamless joints.
    bool  tight_proxy{ true };
    // Experimental desktop path: every drawable G-code edge owns one pill SDF
    // and a snug proxy with a fixed 0.2 mm end overlap. Hardware depth chooses
    // the visible union instead of a parent polyline SDF sharing its surface.
    bool  individual_edge_sdf{ false };
    // Merge gentle, non-collinear G1s into a parent SDF only while their
    // physical centreline fits a 2 mm strip, then submit one chunk proxy and
    // let depth resolve between those skinny strips.
    bool  skinny_chunk_sdf{ true };
    // Desktop preview only: while the camera is moving (or a just-started
    // full-quality frame hasn't finished yet), draw the cheap unshaded-mesh
    // fast preview instead of the SDF raymarch, and resolve to the real
    // raymarched frame in the background as soon as the GPU is free and the
    // camera has stopped moving.
    bool  fast_preview_while_moving{ true };
    // Delay after the latest camera/content change before a detailed frame is
    // submitted. A non-zero delay keeps a short navigation pause from putting
    // an expensive, non-cancellable GL job in front of the next fast frame.
    float fast_preview_debounce_ms{ 120.0f };
    // Cross-fade duration from the stock raster tube to a completed detailed
    // frame. Zero swaps immediately.
    float fast_preview_fade_ms{ 90.0f };
    // Desktop only: populate a cheap old-preview-style inner diamond depth
    // map, then use it to reject fully hidden detailed-bead proxy fragments.
    // The diamonds are deliberately shrunken inside the SDF bead, so this
    // changes work only, never the rendered surface.
    bool  inner_core_depth_guard{ true };
    // Debug overlays: draw the live proxy meshes as wireframes on top of the
    // normal SDF result. Conservative = inner-core depth diamonds; bounding =
    // the AABB / oriented boxes the SDF path rasterizes; vanilla = the
    // 0.35× fast-preview diamonds used while the camera moves.
    bool  debug_wireframe_conservative{ false };
    bool  debug_wireframe_bounding{ false };
    bool  debug_wireframe_vanilla{ false };
    // When true, skip the SDF raymarch colour pass so proxy wireframe overlays
    // are unobstructed. Bounding/conserv/vanilla lines also draw without depth.
    bool  debug_hide_raytraced{ false };
};

// GPU timings for one or more consecutive depth buckets. The explicit profiler
// groups small ranges so its queries do not become a material frame cost.
struct FrameRenderBucketProfile
{
    size_t first_bucket{ 0 };
    size_t last_bucket{ 0 };
    size_t instance_count{ 0 };
    double depth_snapshot_ms{ 0.0 };
    double render_ms{ 0.0 };
};

// Per-frame renderer timings. Values are populated only while explicit frame
// profiling is enabled; profiling synchronizes the GPU and must stay off in
// interactive rendering.
struct FrameRenderProfile
{
    double segment_setup_ms{ 0.0 };
    double nearest_bucket_ms{ 0.0 };
    double guarded_buckets_ms{ 0.0 };
    double depth_snapshot_ms{ 0.0 };
    double inner_core_depth_ms{ 0.0 };
    double options_ms{ 0.0 };
    size_t bucket_count{ 0 };
    std::vector<FrameRenderBucketProfile> buckets;
};

// Progress returned by an exact detailed render accumulated over multiple
// calls into the same framebuffer.
struct ProgressiveRenderResult
{
    size_t next_offset{ 0 };
    size_t total_count{ 0 };
    bool complete{ true };
};

//
// Option marker shape (preview) — applies to all option markers (retract,
// unretract, seam, tool change, etc.).
// ExtrusionPuck is a rounded end-cap 5% wider and 10% taller than the
// preceding extrusion, topped by a 0.3-layer-height center sprue.
//
enum class ERetractMarkerStyle : uint8_t
{
    ExtrusionPuck = 0,
};

struct RetractMarkerSettings
{
    ERetractMarkerStyle style{ ERetractMarkerStyle::ExtrusionPuck };
    float size_factor{ 1.0f };
    // By default all option markers inherit the active filament/tool colour.
    // Disable to render them with their individual option palette entries.
    bool use_filament_color{ true };
};

//
// Axis aligned box in 3 dimensions
// [0] -> { min_x, min_y, min_z }
// [1] -> { max_x, max_y, max_z }
//
using AABox = std::array<Vec3, 2>;

//
// One dimensional natural numbers interval
// [0] -> min
// [1] -> max
//
using Interval = std::array<std::size_t, 2>;

// Render-only parent-chunk information exposed for the interactive chunk
// inspector. Source edges refer to the original G-code stream, while
// render_start is the internal vertex used by the GPU chunk descriptor.
struct ExtrusionChunkDebugInfo
{
    Interval source_edges{ size_t(-1), size_t(-1) }; // inclusive
    size_t render_start{ size_t(-1) };
    size_t core_vertex_count{ 0 };
    size_t sdf_vertex_count{ 0 };
    size_t tight_proxy_count{ 0 };
    size_t depth_bucket{ 0 };
    uint32_t break_cause{ 0 };
    bool coalesced_straight_run{ false };
};

//
// View types
//
enum class EViewType : uint8_t
{
    Summary, // ORCA
    FeatureType,
    ColorPrint,
    Speed,
    ActualSpeed,
    Height,
    Width,
    VolumetricFlowRate,
    ActualVolumetricFlowRate,
    LayerTimeLinear,
    LayerTimeLogarithmic,
    FanSpeed,
    Temperature,
// ORCA: Add Pressure Advance visualization support
    PressureAdvance,
    // ORCA: Add Acceleration visualization support
    Acceleration,
    // ORCA: Add Jerk visualization support
    Jerk,
    Tool,
    COUNT
};

static constexpr std::size_t VIEW_TYPES_COUNT = static_cast<std::size_t>(EViewType::COUNT);

//
// Move types
//
enum class EMoveType : uint8_t
{
    Noop,
    Retract,
    Unretract,
    Seam,
    ToolChange,
    ColorChange,
    PausePrint,
    CustomGCode,
    Travel,
    Wipe,
    Extrude,
    COUNT
};

static constexpr std::size_t MOVE_TYPES_COUNT = static_cast<std::size_t>(EMoveType::COUNT);

//
// Extrusion roles
//
enum class EGCodeExtrusionRole : uint8_t
{
      // This enum is used as in index into extrusion_roles_visibility.
      // Better only add things to the end.
	  None,
	  Perimeter,
	  ExternalPerimeter,
	  OverhangPerimeter,
	  InternalInfill,
	  SolidInfill,
	  TopSolidInfill,
	  Ironing,
	  BridgeInfill,
	  GapFill,
	  Skirt,
	  SupportMaterial,
	  SupportMaterialInterface,
	  WipeTower,
	  Custom,
      // ORCA
      BottomSurface,
      InternalBridgeInfill,
      Brim,
      SupportTransition,
      Mixed,
    COUNT
};

static constexpr std::size_t GCODE_EXTRUSION_ROLES_COUNT = static_cast<std::size_t>(EGCodeExtrusionRole::COUNT);

//
// Option types
//
enum class EOptionType : uint8_t
{
    // This enum is used as in index into options_visibility.
    // Better only add things to the end.
    Travels,
    Wipes,
    Retractions,
    Unretractions,
    Seams,
    ToolChanges,
    ColorChanges,
    PausePrints,
    CustomGCodes,
#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    CenterOfGravity,
    ToolMarker,
#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS
    COUNT
};

static constexpr std::size_t OPTION_TYPES_COUNT = static_cast<std::size_t>(EOptionType::COUNT);

//
// Time modes
//
enum class ETimeMode : uint8_t
{
    Normal,
    Stealth,
    COUNT
};

static constexpr std::size_t TIME_MODES_COUNT = static_cast<std::size_t>(ETimeMode::COUNT);

//
// Color range types
//
enum class EColorRangeType : uint8_t
{
    Linear,
    Logarithmic,
    COUNT
};

static constexpr std::size_t COLOR_RANGE_TYPES_COUNT = static_cast<std::size_t>(EColorRangeType::COUNT);

//
// Predefined colors
//
static const Color DUMMY_COLOR{ 64, 64, 64 };

//
// Mapping from EMoveType to EOptionType
// Returns EOptionType::COUNT if the given move type does not correspond
// to any option type.
//
extern EOptionType move_type_to_option(EMoveType type);

//
// Returns the linear interpolation between the two given colors
// at the given t.
// t is clamped in the range [0..1]
//
extern Color lerp(const Color& c1, const Color& c2, float t);

} // namespace libvgcode

#endif // VGCODE_TYPES_HPP
