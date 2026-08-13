#ifndef slic3r_SupportFootprint_hpp_
#define slic3r_SupportFootprint_hpp_

#include "ExPolygon.hpp"
#include "ExPolygonSerialize.hpp"
#include "Point.hpp"

#include <cstdint>
#include <string>

namespace Slic3r {

class Print;
class PrintObject;
class ModelObject;
class ModelInstance;
class DynamicPrintConfig;

/// Status of a cached bed footprint that includes supports / brims.
/// Verified  = captured from a real slice (solid yellow "no parking" outline).
/// Estimated = best-guess before any slice (dashed / translucent).
/// Stale     = was verified, but settings changed slightly; keep outline, mark unverified.
enum class SupportFootprintStatus : int {
    None      = 0,
    Estimated = 1,
    Verified  = 2,
    Stale     = 3,
};

/// Per-ModelObject cache of the bed contact footprint (object + supports + brim).
/// Geometry is stored in arrange-polygon space: Z-rotation and XY translation of the
/// instance are NOT baked in (same convention as ModelInstance::get_arrange_polygon).
/// That way XY moves and Z rotates keep the outline stuck to the object without reslicing.
struct SupportFootprint
{
    ExPolygons              outline;          ///< Full bed footprint (object + support + brim).
    ExPolygons              support_outline;  ///< Support + support-brim only (for distinct glow).
    SupportFootprintStatus  status{SupportFootprintStatus::None};
    bool                    includes_supports{false};
    bool                    includes_brim{false};
    /// Hash of the support/brim-related settings used when the footprint was last verified.
    std::uint64_t           settings_hash{0};

    bool empty() const { return outline.empty(); }
    bool has_usable() const {
        return !outline.empty() &&
               (status == SupportFootprintStatus::Verified ||
                status == SupportFootprintStatus::Stale ||
                status == SupportFootprintStatus::Estimated);
    }
    bool is_verified() const { return status == SupportFootprintStatus::Verified && !outline.empty(); }
    bool is_unverified() const {
        return !outline.empty() &&
               (status == SupportFootprintStatus::Estimated || status == SupportFootprintStatus::Stale);
    }

    void clear() {
        outline.clear();
        support_outline.clear();
        status             = SupportFootprintStatus::None;
        includes_supports  = false;
        includes_brim      = false;
        settings_hash      = 0;
    }

    template<class Archive> void serialize(Archive &ar)
    {
        ar(outline, support_outline, status, includes_supports, includes_brim, settings_hash);
    }
};

/// Hash of the settings that affect support/brim bed footprints.
std::uint64_t support_footprint_settings_hash(const ModelObject &object, const DynamicPrintConfig &global);

/// Extract first-layer bed footprint for one PrintObject (PrintObject-local / lslices space).
/// Returns (full_outline, support_only_outline).
std::pair<ExPolygons, ExPolygons> extract_print_object_bed_footprint(const PrintObject &object);

/// Convert PrintObject-local (lslices) polygons into arrange-polygon space for the given instance.
ExPolygons footprint_to_arrange_space(const ExPolygons &print_object_local,
                                      const PrintObject &object,
                                      const ModelInstance &instance);

/// Cache verified footprints onto each ModelObject after a successful slice (skirt/brim done).
void cache_support_footprints_from_print(Print &print);

/// Build a best-guess (Estimated) footprint from mesh convex hull + support/brim heuristics.
/// Used before the first slice so arrange / overlay have something to show.
void ensure_estimated_support_footprint(ModelObject &object, const DynamicPrintConfig &global);

/// Mark existing Verified footprints Stale when support/brim settings change (keep geometry).
void mark_support_footprints_stale_if_settings_changed(ModelObject &object, const DynamicPrintConfig &global);

/// World-space (bed) polygons for drawing, applying current instance XY + Z rotation.
Polygons support_footprint_world_polygons(const ModelObject &object, const ModelInstance &instance);

/// Copy footprints from Print's model objects onto a destination Model (same ObjectIDs).
void sync_support_footprints_to_model(const Print &print, Model &dst_model);

} // namespace Slic3r

#endif // slic3r_SupportFootprint_hpp_
