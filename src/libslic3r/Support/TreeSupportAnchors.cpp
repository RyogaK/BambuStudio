#include "TreeSupport.hpp"
#include "../ClipperUtils.hpp"
#include "../Layer.hpp"
#include "../Print.hpp"

#include <map>
#include <tbb/parallel_for.h>

namespace Slic3r {

void TreeSupport::prepare_anchors()
{
    m_anchors.prepare(*m_object, m_support_params);
    if (!m_anchors.size())
        return;
    const size_t count = m_anchors.size();
    auto blockers = m_object->slice_support_blockers();
    m_object->project_and_append_custom_facets(false, EnforcerBlockerType::BLOCKER, blockers);
    m_anchor_sites.resize(count);
    m_anchor_contacts.resize(count);
    tbb::parallel_for(size_t(1), count, [&](size_t id) {
        if (!m_object->print()->canceled())
            m_anchor_contacts[id] = m_anchors.collect(*m_object->get_layer(id), m_support_params, blockers, {}, m_anchor_sites[id]);
    });
    if (m_support_params.support_style != smsTreeOrganic)
        m_ts_data = std::make_shared<TreeSupportData>(*m_object, m_ts_data->m_xy_distance, m_ts_data->m_radius_sample_resolution, &m_anchors);
}

namespace {

// Work on the tree generator's extrusion entities, while the actual branch
// walls and interface spacing are known and before print order is chosen.
template<class Fn>
void visit_paths(const ExtrusionEntity &entity, const Fn &fn)
{
    if (entity.is_collection()) {
        for (const auto *child : static_cast<const ExtrusionEntityCollection &>(entity).entities)
            visit_paths(*child, fn);
    } else if (const auto *path = dynamic_cast<const ExtrusionPath *>(&entity))
        fn(*path);
    else if (entity.is_loop()) {
        for (const auto &path : static_cast<const ExtrusionLoop &>(entity).paths)
            fn(path);
    } else if (const auto *multi = dynamic_cast<const ExtrusionMultiPath *>(&entity))
        for (const auto &path : multi->paths)
            fn(path);
}

struct RingLevel {
    double z, height;
    SupportLayer *support;
    ExPolygons base;

    void sample(bool matching_interface)
    {
        if (!support)
            return;
        Polygons paths;
        visit_paths(support->support_fills, [&](const ExtrusionPath &path) {
            if (path.role() == erSupportMaterial || path.role() == erSupportTransition ||
                (matching_interface && path.role() == erSupportMaterialInterface))
                path.polygons_covered_by_width(paths, 0.f);
        });
        base = union_ex(paths);
    }
};

// Preserve the native path order, roles and widths outside the seat. Cutting
// centre lines at the outer radius alone would double-extrude half a bead.
void reserve_ring(ExtrusionEntityCollection &group, const Point &center, double outer)
{
    ExtrusionEntityCollection original;
    original.entities.swap(group.entities);
    for (auto &owned : original.entities) {
        auto *entity = owned;
        if (entity->is_collection()) {
            auto &sub = static_cast<ExtrusionEntityCollection &>(*entity);
            reserve_ring(sub, center, outer);
            if (!sub.empty()) {
                group.entities.push_back(entity);
                owned = nullptr;
            }
            continue;
        }
        bool hit = false;
        visit_paths(*entity, [&](const ExtrusionPath &path) {
            const double r = outer + scale_(path.width * 0.5);
            if (get_extents(path.polyline).inflated(coord_t(r)).contains(center) &&
                !intersection_pl(path.polyline, Polygons{IslandAnchors::disk(center, r)}).empty())
                hit = true;
        });
        if (!hit) {
            group.entities.push_back(entity);
            owned = nullptr;
            continue;
        }
        visit_paths(*entity, [&](const ExtrusionPath &path) {
            const Polygon mask = IslandAnchors::disk(center, outer + scale_(path.width * 0.5));
            for (Polyline &part : diff_pl(path.polyline, Polygons{mask}))
                if (part.length() >= scale_(path.width * 0.5))
                    group.append(ExtrusionPath(std::move(part), path));
        });
    }
}

bool seat_ring(PrintObject &object, const IslandAnchorWall::Candidate &site, const SupportParameters &params,
               const ExPolygon &bed, const IslandAnchors &geometry, const Layer &layer, std::vector<RingLevel> &levels,
               std::map<double, Polygons> &reserved)
{
    const auto &slicing = object.slicing_parameters();
    const double width = params.support_material_flow.scaled_width();
    const double radius = (site.seam - site.center).cast<double>().norm();
    const double outer = radius + 0.5 * width;
    const Polygon disk = IslandAnchors::disk(site.center, outer);
    if (!diff(Polygons{disk}, to_polygons(bed)).empty())
        return false;
    const Polygon rim = IslandAnchors::disk(site.center, radius);
    const Polygons wall = offset(rim.split_at_first_point(), float(width * 0.5));
    const Polygons clearance = offset(disk, float(scale_(params.gap_xy)));
    const double min_overlap = 0.3 * area(wall);
    const double top = layer.bottom_z();
    size_t depth = 0;
    int start = -1;
    // Grow the shell only as far as a real, matching support extrusion.
    // Never put a lid over a hollow branch or build on a release interface.
    const Layer *below = layer.lower_layer;
    for (const auto &level : levels) {
        if (depth && level.z <= top - slicing.gap_support_object + EPSILON &&
            area(intersection(wall, to_polygons(level.base))) >= min_overlap) {
            // Begin the first turn on the branch, even when only part of the
            // circle overlaps the wall below. Subsequent turns lie on that rim.
            auto supported = [&](const Point &p) {
                return std::any_of(level.base.begin(), level.base.end(), [&](const ExPolygon &poly) { return poly.contains(p); });
            };
            auto it = std::find_if(rim.points.begin(), rim.points.end(), supported);
            if (it != rim.points.end()) {
                start = int(it - rim.points.begin());
                break;
            }
        }
        if (level.height < slicing.min_layer_height - EPSILON || level.height > slicing.max_layer_height + EPSILON ||
            !intersection(Polygons{disk}, reserved[level.z]).empty())
            return false;
        while (below && below->bottom_z() >= level.z - EPSILON)
            below = below->lower_layer;
        const double bottom = level.z - level.height;
        for (auto *model = below; model && model->print_z > bottom - slicing.gap_object_support + EPSILON; model = model->lower_layer) {
            const auto &slices = geometry.slices(*model);
            if (model->print_z > bottom + EPSILON ? !intersection(slices, clearance).empty() :
                                                   !intersection(slices, Polygons{disk}).empty())
                return false;
        }
        ++depth;
    }
    if (start < 0)
        return false;

    const Polyline ring = rim.split_at_index(start);
    for (size_t i = 0; i < depth; ++i) {
        RingLevel &level = levels[i];
        if (!level.support) {
            auto &all = object.support_layers();
            auto it = std::lower_bound(all.begin(), all.end(), level.z,
                                       [](const SupportLayer *s, double z) { return s->print_z < z; });
            it = object.insert_support_layer(it, size_t(it - all.begin()), 0, level.height, level.z, -1.);
            level.support = *it;
            if (it != all.begin()) {
                level.support->lower_layer = *(it - 1);
                level.support->lower_layer->upper_layer = level.support;
            }
            if (it + 1 != all.end()) {
                level.support->upper_layer = *(it + 1);
                level.support->upper_layer->lower_layer = level.support;
            }
            for (++it; it != all.end(); ++it)
                (*it)->set_id(size_t(it - all.begin()));
        }
        SupportLayer &support = *level.support;
        reserve_ring(support.support_fills, site.center, outer);
        const Flow flow = params.support_material_flow.with_height(float(level.height));
        ExtrusionPath path(erSupportTransition, flow.mm3_per_mm(), flow.width(), flow.height());
        path.polyline = ring;
        support.support_fills.append(std::move(path));
        support.support_islands = union_ex(support.support_islands, ExPolygons{ExPolygon(disk)});
        support.lslices_bboxes.clear();
        for (const auto &island : support.support_islands)
            support.lslices_bboxes.push_back(get_extents(island));
        reserved[level.z].push_back(disk);
    }
    return true;
}

} // namespace

void TreeSupport::finish_anchors()
{
    std::map<double, Polygons> reserved;
    const bool same = !m_support_params.has_top_contacts || m_support_params.can_merge_support_regions;
    for (size_t id = 1; id < m_anchor_sites.size(); ++id) {
        auto &sites = m_anchor_sites[id];
        if (sites.walls.empty())
            continue;
        throw_on_cancel();
        Layer *layer = m_object->get_layer(id);
        const double top = layer->bottom_z();
        std::vector<RingLevel> levels;
        double z = top;
        const double floor = top - m_slicing_params.gap_support_object;
        const double limit = floor - (m_support_params.num_top_interface_layers + 3) * m_slicing_params.layer_height;
        while (z > EPSILON && z >= limit - EPSILON) {
            const auto &all = m_object->support_layers();
            auto it = std::upper_bound(all.begin(), all.end(), z + EPSILON,
                                       [](double z, const SupportLayer *s) { return z < s->print_z; });
            if (it == all.begin() || (it != all.end() && (*it)->bottom_z() < z - EPSILON))
                break;
            auto *support = *--it;
            double h = support->height;
            if (support->print_z < z - EPSILON) {
                const double gap = z - support->print_z;
                h = gap / std::ceil((gap - EPSILON) / m_slicing_params.max_layer_height);
                support = nullptr;
            } else
                z = support->print_z;
            if (h <= EPSILON)
                break;
            levels.push_back({z, h, support, {}});
            levels.back().sample(same);
            z -= h;
        }
        if (levels.empty())
            continue;
        if (same && m_slicing_params.gap_support_object <= EPSILON) {
            // Leave a small allowance for simplification and arc fitting at the edge of a bead.
            const double tolerance = 0.05 * m_support_params.support_material_flow.scaled_width();
            sites.reuse_contacts(*layer, offset(levels.front().base, float(-tolerance)));
        }
        sites.install(*layer, [&](const IslandAnchorWall::Candidate &site) {
            auto place = [&](const IslandAnchorWall::Candidate &tip) {
                return seat_ring(*m_object, tip, m_support_params, m_machine_border, m_anchors, *layer, levels, reserved);
            };
            if (place(site))
                return true;
            // A merged branch can leave its wall off centre. Pivot the rim
            // around the same model vertex, within the outward-facing sector.
            const double width = m_support_params.support_material_flow.scaled_width();
            const Vec2d axis = (site.center - site.seam).cast<double>();
            const double max_radius = std::min(IslandAnchors::max_rim_radius * width,
                                               0.5 * (scale_(m_object_config->tree_support_branch_diameter.value) - width));
            const double radius = axis.norm();
            for (double r : {radius, max_radius}) {
                if (r < radius)
                    continue;
                for (int angle : {0, 30, -30, 60, -60}) {
                    if (!angle && r == radius)
                        continue;
                    const Point center = site.seam + (Eigen::Rotation2Dd(angle * PI / 180.) * axis.normalized() * r).cast<coord_t>();
                    if (std::any_of(layer->lslices.begin(), layer->lslices.end(),
                                    [&](const ExPolygon &poly) { return poly.contour.contains(center); }))
                        continue;
                    const Polygons disk{IslandAnchors::disk(center, r + 0.5 * width)};
                    if (intersection(disk, sites.keep_out).empty() && place({site.seam, center}))
                        return true;
                }
            }
            return false;
        });
    }
}

} // namespace Slic3r
