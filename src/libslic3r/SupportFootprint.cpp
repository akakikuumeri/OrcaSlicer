#include "SupportFootprint.hpp"

#include "ClipperUtils.hpp"
#include "Geometry.hpp"
#include "Layer.hpp"
#include "Model.hpp"
#include "Print.hpp"
#include "PrintConfig.hpp"

#include <boost/functional/hash.hpp>
#include <cmath>

namespace Slic3r {

static void hash_combine_str(std::uint64_t &seed, const std::string &s)
{
    boost::hash_combine(seed, s);
}

template<typename T>
static void hash_combine_val(std::uint64_t &seed, const T &v)
{
    boost::hash_combine(seed, v);
}

static const ConfigOption *resolve_opt(const ModelObject &object, const DynamicPrintConfig &global, const char *key)
{
    if (object.config.has(key))
        return object.config.option(key);
    return global.option(key);
}

std::uint64_t support_footprint_settings_hash(const ModelObject &object, const DynamicPrintConfig &global)
{
    std::uint64_t seed = 0;

    auto bool_opt = [&](const char *key) {
        if (auto *o = dynamic_cast<const ConfigOptionBool *>(resolve_opt(object, global, key)))
            hash_combine_val(seed, o->value);
    };
    auto float_opt = [&](const char *key) {
        if (auto *o = dynamic_cast<const ConfigOptionFloat *>(resolve_opt(object, global, key)))
            hash_combine_val(seed, o->value);
    };
    auto int_opt = [&](const char *key) {
        if (auto *o = dynamic_cast<const ConfigOptionInt *>(resolve_opt(object, global, key)))
            hash_combine_val(seed, o->value);
    };
    auto enum_opt = [&](const char *key) {
        if (auto *o = resolve_opt(object, global, key))
            hash_combine_str(seed, o->serialize());
    };

    bool_opt("enable_support");
    enum_opt("support_type");
    enum_opt("support_style");
    float_opt("support_threshold_angle");
    float_opt("tree_support_branch_diameter");
    float_opt("tree_support_branch_diameter_angle");
    float_opt("tree_support_branch_distance");
    float_opt("tree_support_brim_width");
    float_opt("raft_first_layer_expansion");
    int_opt("enforce_support_layers");
    bool_opt("support_on_build_plate_only");

    enum_opt("brim_type");
    float_opt("brim_width");
    float_opt("brim_object_gap");
    bool_opt("brim_ears");

    // Mesh identity: volume count + approximate size so flipping/replacing clears the cache.
    hash_combine_val(seed, object.volumes.size());
    if (!object.instances.empty()) {
        BoundingBoxf3 bb = object.instance_bounding_box(0);
        hash_combine_val(seed, int(std::lround(bb.size().x() * 10)));
        hash_combine_val(seed, int(std::lround(bb.size().y() * 10)));
        hash_combine_val(seed, int(std::lround(bb.size().z() * 10)));
        // Non-Z rotation / scale change the print geometry fundamentally.
        const auto &inst = *object.instances.front();
        hash_combine_val(seed, int(std::lround(inst.get_rotation().x() * 1000)));
        hash_combine_val(seed, int(std::lround(inst.get_rotation().y() * 1000)));
        hash_combine_val(seed, int(std::lround(inst.get_scaling_factor().x() * 1000)));
        hash_combine_val(seed, int(std::lround(inst.get_scaling_factor().y() * 1000)));
        hash_combine_val(seed, int(std::lround(inst.get_scaling_factor().z() * 1000)));
    }

    return seed;
}

std::pair<ExPolygons, ExPolygons> extract_print_object_bed_footprint(const PrintObject &object)
{
    ExPolygons object_islands;
    ExPolygons support_islands;

    if (!object.layers().empty()) {
        object_islands = object.layers().front()->lslices;
    }

    if (!object.support_layers().empty()) {
        const SupportLayer *sl = object.support_layers().front();
        if (sl->support_type == stInnerTree) {
            support_islands = sl->lslices;
        } else if (sl->support_type == stInnerNormal) {
            Polygons covered;
            sl->support_fills.polygons_covered_by_spacing(covered, float(SCALED_EPSILON));
            support_islands = union_ex(covered);
        }
    }

    // Brim extrusion collections are stored on Print keyed by ObjectID (PrintObject-local coords).
    const Print *print = object.print();
    if (print) {
        const auto &brim_map = print->get_brimMap();
        auto it_obj = brim_map.find(object.id());
        if (it_obj != brim_map.end()) {
            Polygons covered;
            it_obj->second.polygons_covered_by_spacing(covered, float(SCALED_EPSILON));
            append(object_islands, union_ex(covered));
        }
        const auto &sup_brim_map = print->get_supportBrimMap();
        auto it_sup = sup_brim_map.find(object.id());
        if (it_sup != sup_brim_map.end()) {
            Polygons covered;
            it_sup->second.polygons_covered_by_spacing(covered, float(SCALED_EPSILON));
            append(support_islands, union_ex(covered));
        }
    }

    ExPolygons support_only = union_ex(support_islands);
    ExPolygons full         = union_ex(object_islands, support_only);
    // Light simplification to keep overlay/arrange cheap.
    full         = expolygons_simplify(full, scaled<double>(0.2));
    support_only = expolygons_simplify(support_only, scaled<double>(0.2));
    return {std::move(full), std::move(support_only)};
}

ExPolygons footprint_to_arrange_space(const ExPolygons &print_object_local,
                                      const PrintObject &object,
                                      const ModelInstance &instance)
{
    if (print_object_local.empty())
        return {};

    // lslices + shift = world (plate-local). shift = scaled(XY) + center_offset (+ plate, ignored via shift_without_plate_offset).
    // Arrange poly convention: geometry without XY translation and without Z rotation.
    const Point center = object.center_offset();
    const double rot_z = instance.get_rotation(Z);

    ExPolygons out = print_object_local;
    for (ExPolygon &ep : out) {
        // Undo centering → mesh XY with Z rotation still baked from the PrintObject trafo.
        ep.translate(center);
        // Strip Z rotation so ArrangePolygon can re-apply it via its rotation field.
        if (std::abs(rot_z) > EPSILON)
            ep.rotate(-rot_z);
    }
    return union_ex(out);
}

void cache_support_footprints_from_print(Print &print)
{
    const DynamicPrintConfig &global = print.full_print_config();

    for (PrintObject *po : print.objects()) {
        ModelObject *mo = po->model_object();
        if (!mo || po->instances().empty())
            continue;

        auto [full_po, support_po] = extract_print_object_bed_footprint(*po);
        if (full_po.empty())
            continue;

        // Convert using the first instance; all instances of a PrintObject share the same trafo
        // aside from XY shift (which is not baked into the cache).
        const ModelInstance *mi = po->instances().front().model_instance;
        if (!mi)
            continue;

        SupportFootprint fp;
        fp.outline            = footprint_to_arrange_space(full_po, *po, *mi);
        fp.support_outline    = footprint_to_arrange_space(support_po, *po, *mi);
        fp.includes_supports  = !support_po.empty();
        fp.includes_brim      = print.has_brim();
        fp.settings_hash      = support_footprint_settings_hash(*mo, global);
        fp.status             = SupportFootprintStatus::Verified;

        if (fp.outline.empty())
            continue;

        mo->support_footprint = std::move(fp);
    }
}

void Print::cache_support_footprints()
{
    cache_support_footprints_from_print(*this);
}

void ensure_estimated_support_footprint(ModelObject &object, const DynamicPrintConfig &global)
{
    if (object.support_footprint.has_usable() &&
        object.support_footprint.status != SupportFootprintStatus::Estimated)
        return;
    if (object.instances.empty())
        return;

    auto *enable = dynamic_cast<const ConfigOptionBool *>(resolve_opt(object, global, "enable_support"));
    auto *brim_t = dynamic_cast<const ConfigOptionEnum<BrimType> *>(resolve_opt(object, global, "brim_type"));
    bool  supports_on = enable && enable->value;
    bool  brim_on     = brim_t && brim_t->value != btNoBrim;
    // Only show a best-guess overlay when supports or brim will expand the bed footprint.
    if (!supports_on && !brim_on)
        return;

    const ModelInstance &inst = *object.instances.front();

    // Same hull construction as get_arrange_polygon.
    Vec3d rotation = inst.get_rotation();
    rotation.z()   = 0.;
    Geometry::Transformation t(inst.get_transformation());
    t.set_offset(inst.get_offset().z() * Vec3d::UnitZ());
    t.set_rotation(rotation);
    Polygon hull = object.convex_hull_2d(t.get_matrix());
    if (hull.empty())
        return;

    double inflate_mm = 0.;
    auto *stype  = dynamic_cast<const ConfigOptionEnum<SupportType> *>(resolve_opt(object, global, "support_type"));
    if (supports_on && stype) {
        if (stype->value == stNormalAuto || stype->value == stNormal)
            inflate_mm = 6.;
        else
            inflate_mm = 24.; // tree / hybrid heuristic (matches ModelArrange)
    }

    auto *brim_w = dynamic_cast<const ConfigOptionFloat *>(resolve_opt(object, global, "brim_width"));
    if (brim_on && brim_w)
        inflate_mm = std::max(inflate_mm, brim_w->value);

    ExPolygons outline = {ExPolygon(hull)};
    if (inflate_mm > 0.) {
        outline = offset_ex(outline, scaled(inflate_mm));
    }

    SupportFootprint fp;
    fp.outline           = std::move(outline);
    fp.support_outline   = supports_on ? diff_ex(fp.outline, ExPolygons{ExPolygon(hull)}) : ExPolygons{};
    fp.includes_supports = supports_on;
    fp.includes_brim     = brim_on;
    fp.settings_hash     = support_footprint_settings_hash(object, global);
    fp.status            = SupportFootprintStatus::Estimated;
    object.support_footprint = std::move(fp);
}

void mark_support_footprints_stale_if_settings_changed(ModelObject &object, const DynamicPrintConfig &global)
{
    if (object.support_footprint.status != SupportFootprintStatus::Verified)
        return;
    const std::uint64_t h = support_footprint_settings_hash(object, global);
    if (h != object.support_footprint.settings_hash)
        object.support_footprint.status = SupportFootprintStatus::Stale;
}

Polygons support_footprint_world_polygons(const ModelObject &object, const ModelInstance &instance)
{
    const SupportFootprint &fp = object.support_footprint;
    if (fp.outline.empty())
        return {};

    ExPolygons world = fp.outline;
    const double rot_z = instance.get_rotation(Z);
    const Point  tr{scaled(instance.get_offset(X)), scaled(instance.get_offset(Y))};
    for (ExPolygon &ep : world) {
        if (std::abs(rot_z) > EPSILON)
            ep.rotate(rot_z);
        ep.translate(tr);
    }
    return to_polygons(world);
}

void sync_support_footprints_to_model(const Print &print, Model &dst_model)
{
    for (const PrintObject *po : print.objects()) {
        const ModelObject *src = po->model_object();
        if (!src || src->support_footprint.empty())
            continue;
        for (ModelObject *dst : dst_model.objects) {
            if (dst->id() == src->id()) {
                dst->support_footprint = src->support_footprint;
                break;
            }
        }
    }
}

} // namespace Slic3r
