#include "TreeSupport.hpp"
#include "../ClipperUtils.hpp"
#include "../Layer.hpp"
#include "../Print.hpp"

#include <tbb/parallel_for.h>

namespace Slic3r {

namespace {

// The center of a hollow tip moves on an arc around the required point.
// Clip that arc to the space available to the entire tip. Try the middle
// of each free interval so that small rounding errors do not cause contact.
Points free_tip_centers(const IslandAnchorWall::Candidate &candidate, double width, const Polygons &clearance,
                        const Polygons &blockers, const Polygons &tips, const Polygons &bed, const ExPolygons &islands, double resolution)
{
    const Vec2d axis = (candidate.center - candidate.seam).cast<double>();
    const double radius = axis.norm() + 0.5 * width;
    const BoundingBox bounds = BoundingBox(candidate.seam, candidate.seam).inflated(coord_t(2. * radius));
    // Keep at least half the radial displacement outward. Bound the
    // chord error by the slicing resolution, then recheck the exact disk.
    constexpr double sector = PI / 3.;
    const double error = std::clamp(resolution, 1., radius);
    const int steps = std::max(1, int(std::ceil(sector / (2. * std::acos(1. - error / radius)))));
    Polyline arc;
    for (int i = -steps; i <= steps; ++i)
        arc.points.emplace_back(candidate.seam + (Eigen::Rotation2Dd(sector * i / steps) * axis).cast<coord_t>());
    Polylines free = intersection_pl(arc, offset(bed, -radius));
    for (const Polygons *obstacles : {&clearance, &blockers, &tips}) {
        if (free.empty())
            return {};
        const auto local = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*obstacles, bounds);
        if (!local.empty())
            free = diff_pl(free, offset(local, radius, ClipperLib::jtRound, scale_(0.001)));
    }
    for (const ExPolygon &island : islands)
        if (get_extents(island).overlap(bounds))
            free = diff_pl(free, Polygons{island.contour});
    std::stable_sort(free.begin(), free.end(), [](const Polyline &a, const Polyline &b) { return a.length() > b.length(); });
    Points centers;
    for (const auto &part : free) {
        const Vec2d a = (part.first_point() - candidate.seam).cast<double>();
        const Vec2d b = (part.last_point() - candidate.seam).cast<double>();
        centers.emplace_back(candidate.seam + ((a + b).normalized() * axis.norm()).cast<coord_t>());
    }
    return centers;
}

} // namespace

void TreeSupport::prepare_anchors()
{
    m_anchors.prepare(*m_object, m_support_params);
    if (!m_anchors.size())
        return;
    const size_t count = m_anchors.size();
    auto blockers = m_object->slice_support_blockers();
    m_object->project_and_append_custom_facets(false, EnforcerBlockerType::BLOCKER, blockers);
    size_t contact_depth = 1;
    if (m_support_params.support_style == smsTreeOrganic) {
        const TreeSupport3D::TreeSupportSettings config{TreeSupport3D::TreeSupportMeshGroupSettings{*m_object}, m_slicing_params};
        contact_depth = std::max(contact_depth, config.z_distance_top_layers);
    }
    m_anchor_sites.resize(count);
    m_anchor_contacts.resize(count);
    tbb::parallel_for(size_t(1), count, [&](size_t id) {
        if (m_object->print()->canceled())
            return;
        const Layer &layer = *m_object->get_layer(id);
        auto &sites = m_anchor_sites[id];
        m_anchors.collect(layer, m_support_params, blockers, {}, sites);
        // Only a continuous, zero-gap roof of the same material can
        // substitute for a branch during planning. Check actual paths later.
        const bool continuous_roof = m_support_params.has_top_contacts && m_support_params.can_merge_support_regions &&
                                     m_object_config->support_interface_spacing.value <= EPSILON;
        if (sites.walls.empty() || (m_slicing_params.gap_support_object <= EPSILON && continuous_roof))
            return;
        const double width = m_support_params.support_material_flow.scaled_width();
        const Polygons bed = to_polygons(m_machine_border);
        // Check the entire vertical span of the tip before reserving an
        // overhang. The bottom clearance still applies below that span.
        const size_t first = id - std::min(id, contact_depth);
        const double floor = m_object->get_layer(first)->bottom_z() - m_slicing_params.gap_object_support;
        Polygons obstacles;
        for (const Layer *l = layer.lower_layer; l && l->print_z > floor + EPSILON; l = l->lower_layer)
            polygons_append(obstacles, to_polygons(m_anchors.slices(*l)));
        const auto clearance = offset(union_ex(obstacles), float(scale_(m_support_params.gap_xy)));
        for (size_t i = first; i < id && i < blockers.size(); ++i)
            polygons_append(sites.keep_out, blockers[i]);
        const double resolution = scaled<double>(m_object->print()->config().resolution.value);
        auto &tips = m_anchor_contacts[id];
        using Candidate = IslandAnchorWall::Candidate;
        auto seed = [&](Candidate &candidate, bool retry) {
            const Vec2d axis = (candidate.center - candidate.seam).cast<double>();
            auto accept = [&](const Point &center) {
                Polygons footprint{IslandAnchors::disk(center, axis.norm() + 0.5 * width)};
                if (!intersection(footprint, tips).empty() || !intersection(footprint, sites.keep_out).empty() ||
                    !intersection(footprint, clearance).empty() || !diff(footprint, bed).empty() ||
                    std::any_of(layer.lslices.begin(), layer.lslices.end(), [&](const ExPolygon &area) {
                        return area.contour.contains(center) ||
                               (!area.contains(candidate.seam) && !intersection(ExPolygons{area}, footprint).empty());
                    }))
                    return false;
                candidate.needs_rotation = false;
                tips.push_back(std::move(footprint.front()));
                return true;
            };
            if (retry) {
                const auto centers = free_tip_centers(candidate, width, clearance, sites.keep_out, tips, bed, layer.lslices, resolution);
                for (const Point &center : centers)
                    if (accept(center))
                        return true;
                return false;
            }
            if (!candidate.needs_rotation)
                for (const int angle : {0, 30, -30, 60, -60})
                    if (accept(candidate.seam + (Eigen::Rotation2Dd(angle * PI / 180.) * axis).cast<coord_t>()))
                        return true;
            return false;
        };
        // Reserve the ordinary contacts before looking for extra ones.
        // A closed wall only needs one seam, open ends and turns are independent.
        auto seed_loop = [&](IslandAnchorWall &wall, bool retry) {
            for (auto &candidate : wall.seams)
                if (seed(candidate, retry))
                    return true;
            return false;
        };
        std::vector<IslandAnchorWall *> pending_loops;
        std::vector<Candidate *> pending_points;
        for (auto &wall : sites.walls) {
            if (!wall.seams.empty() && !seed_loop(wall, false))
                pending_loops.push_back(&wall);
            for (auto &candidate : wall.points)
                if (!seed(candidate, false) && !wall.infill)
                    pending_points.push_back(&candidate);
        }
        for (auto *wall : pending_loops)
            seed_loop(*wall, true);
        for (auto *candidate : pending_points)
            seed(*candidate, true);
    });
    if (m_support_params.support_style != smsTreeOrganic && m_anchors.has_trimmed_slices())
        m_ts_data = std::make_shared<TreeSupportData>(*m_object, m_ts_data->m_xy_distance, m_ts_data->m_radius_sample_resolution, &m_anchors);
}

void TreeSupport::finish_anchors()
{
    // Choose a seam only where a printed branch wall actually reaches it.
    // Smoothing, trimming or a merge may have moved a tip away from its target.
    const bool reuse = m_slicing_params.gap_support_object <= EPSILON &&
                       (!m_support_params.has_top_contacts || m_support_params.can_merge_support_regions);
    for (size_t id = 1; id < m_anchor_sites.size(); ++id) {
        auto &sites = m_anchor_sites[id];
        auto *layer = m_object->get_layer(id);
        sites.apply_model_contacts(*layer);
        if (sites.walls.empty())
            continue;
        throw_on_cancel();
        const auto *support = m_object->get_support_layer_at_printz(layer->bottom_z(), EPSILON);
        if (!support)
            continue;
        Polygons paths;
        const auto flat = support->support_fills.flatten();
        for (const auto *path : flat.entities)
            if (path->role() == erSupportMaterial || (reuse && (path->role() == erSupportMaterialInterface || path->role() == erSupportTransition)))
                path->polygons_covered_by_width(paths, 0.f);
        // This also covers a continuous roof for which seeding was skipped.
        for (auto &wall : sites.walls)
            for (auto *list : {&wall.seams, &wall.points})
                list->erase(std::remove_if(list->begin(), list->end(), [](const auto &c) { return c.needs_rotation; }), list->end());
        sites.reuse_contacts(*layer, offset(union_ex(paths), float(-0.05 * m_support_params.support_material_flow.scaled_width())));
    }
}

} // namespace Slic3r
