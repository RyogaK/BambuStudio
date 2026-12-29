#include "SupportAnchors.hpp"
#include "SupportParameters.hpp"
#include "../ClipperUtils.hpp"
#include "../Layer.hpp"
#include "../Print.hpp"

namespace Slic3r {
namespace {

constexpr double max_island_area = 36.;
constexpr double max_wall_span   = 12.;
bool can_anchor_islands(const PrintObject &object)
{
    const auto &cfg = object.config();
    if (!cfg.support_anchor_small_islands || !cfg.enable_support || !is_auto(cfg.support_type) ||
        object.slicing_parameters().has_raft() || multi_nozzle_diameter_mode_enabled(object.print()->full_print_config()))
        return false;
    const auto extruders = object.print()->object_extruders();
    return extruders.size() == 1 && (cfg.support_filament == 0 || cfg.support_filament == int(extruders.front()) + 1);
}

} // namespace

Polygon IslandAnchors::disk(const Point &point, double radius)
{
    Polygon disk = make_circle_num_segments(radius, 24);
    disk.translate(point);
    return disk;
}

namespace {

const ExtrusionLoop *first_wall(const Layer &layer, const ExPolygon &island)
{
    const BoundingBox box = get_extents(island);
    for (const LayerRegion *region : layer.regions()) {
        for (const ExtrusionEntity *entity : region->perimeters.entities) {
            if (!box.contains(entity->first_point()) || !island.contains(entity->first_point()))
                continue;
            while (entity->is_collection())
                entity = static_cast<const ExtrusionEntityCollection *>(entity)->entities.front();
            return entity->is_loop() ? static_cast<const ExtrusionLoop *>(entity) : nullptr;
        }
    }
    return nullptr;
}

IslandAnchorWall path_anchors(const Polyline &path, bool loop, double width)
{
    IslandAnchorWall wall;
    const Points &p = path.points;
    if (p.size() < 2)
        return wall;
    wall.closed = loop;
    const bool ring = p.front() == p.back();
    const size_t n = p.size() - size_t(ring);
    if (n < 2)
        return wall;
    if (!ring) {
        for (const size_t i : {size_t(0), n - 1}) {
            const Vec2d inward = (p[i == 0 ? 1 : n - 2] - p[i]).cast<double>().normalized();
            wall.points.push_back({p[i], p[i] + (inward * (0.5 * width)).cast<coord_t>()});
        }
    }
    // Work on the joined path, including turns at changes of speed or extrusion role.
    for (size_t i = ring ? 0 : 1; i < (ring ? n : n - 1); ++i) {
        const Vec2d a = (p[i == 0 ? n - 1 : i - 1] - p[i]).cast<double>().normalized();
        const Vec2d b = (p[i + 1] - p[i]).cast<double>().normalized();
        if (a.dot(b) > std::cos(PI / 6.)) {
            const Point inset = ((a + b).normalized() * (0.5 * width)).cast<coord_t>();
            wall.points.push_back({p[i], p[i] + inset});
        }
    }
    if (ring && path.length() <= 6. * width) {
        const Point center = get_extents(path).center();
        auto closest = std::min_element(p.begin(), p.end(), [&](const Point &a, const Point &b) {
            return (a - center).cast<double>().squaredNorm() < (b - center).cast<double>().squaredNorm();
        });
        if ((*closest - center).cast<double>().norm() < IslandAnchors::tip_radius * width)
            wall.points.insert(wall.points.begin(), {*closest, center});
    }
    return wall;
}

bool has_overhanging_turn(const Layer &above, const ExPolygon &island, double width)
{
    for (const auto &next : above.lslices) {
        if (intersection(island, next).empty())
            continue;
        const auto *loop = first_wall(above, next);
        if (loop && !path_anchors(loop->as_polyline(), true, width).points.empty())
            return true;
    }
    return false;
}

// Aim towards the nearest exterior edge, even if the first wall is an
// inner perimeter. The branch centre must be outside the island. Keep the
// hole open, and do not enlarge a tip to reach deep into a wide part.
bool place_tree_contact(IslandAnchorWall::Candidate &tip, const Layer &layer, const ExPolygons &lower, double width)
{
    const auto island = std::find_if(layer.lslices.begin(), layer.lslices.end(),
                                     [&](const ExPolygon &poly) { return poly.contains(tip.seam); });
    if (island == layer.lslices.end() ||
        std::any_of(lower.begin(), lower.end(), [&](const ExPolygon &p) { return p.contains(tip.seam); }))
        return false;
    const Point edge = tip.seam.projection_onto(island->contour);
    const Vec2d out = (edge - tip.seam).cast<double>();
    const double distance = out.norm();
    const auto &cfg = layer.object()->config();
    const double nominal = 0.5 * (scale_(std::min(cfg.tree_support_tip_diameter.value, cfg.tree_support_branch_diameter.value)) - width);
    const double limit = IslandAnchors::max_rim_radius * width;
    const double radius = std::max({width, std::min(nominal, limit), distance + 0.4 * width});
    if (distance < 1. || radius > limit)
        return false;
    tip.center = tip.seam + (out * (radius / distance)).cast<coord_t>();
    return !island->contour.contains(tip.center);
}

} // namespace

// A thin tip can exist in several mesh slices before its first extrusion. Keep those
// empty outlines out of support projection and clearance without changing model slices.
const ExPolygons &IslandAnchors::slices(const Layer &layer) const
{
    if (!m_printed_slices.empty() && m_printed_slices[layer.id()])
        return *m_printed_slices[layer.id()];
    return layer.lslices;
}

void IslandAnchors::prepare(const PrintObject &object, const SupportParameters &params)
{
    m_printed_slices.clear();
    if (!can_anchor_islands(object))
        return;
    const double width = params.support_material_flow.scaled_width();
    m_printed_slices.resize(object.layer_count());
    for (const Layer *layer : object.layers()) {
        if (object.print()->canceled())
            return;
        std::optional<Polylines> paths;
        auto &printed = m_printed_slices[layer->id()];
        for (size_t i = 0; i < layer->lslices.size(); ++i) {
            const ExPolygon &island = layer->lslices[i];
            if (island.area() <= max_island_area * width * width && island.holes.empty()) {
                if (!paths) {
                    paths.emplace();
                    for (const LayerRegion *region : layer->regions()) {
                        region->perimeters.collect_polylines(*paths);
                        region->fills.collect_polylines(*paths);
                        region->thin_fills.collect_polylines(*paths);
                    }
                }
                const BoundingBox box = get_extents(island).inflated(coord_t(width));
                const Polygons margin = offset(ExPolygons{island}, width * 0.5);
                Polylines nearby;
                for (const Polyline &path : *paths) {
                    if (box.overlap(get_extents(path)) && !intersection_pl(path, margin).empty())
                        nearby.push_back(path);
                }
                if (nearby.empty()) {
                    if (!printed)
                        printed.emplace(layer->lslices.begin(), layer->lslices.begin() + i);
                    continue;
                }
                // An island may be printable at one end and taper to an unprinted
                // sliver at the other. Only clear a sliver under an overhanging turn.
                if (layer->upper_layer && has_overhanging_turn(*layer->upper_layer, island, width)) {
                    // Keep a two-line margin around all actual extrusions.
                    const Polygons occupied = offset(nearby, float(2. * width));
                    if (!diff(Polygons{island.contour}, occupied).empty()) {
                        if (!printed)
                            printed.emplace(layer->lslices.begin(), layer->lslices.begin() + i);
                        append(*printed, intersection_ex(Polygons{island.contour}, occupied));
                        continue;
                    }
                }
            }
            if (printed)
                printed->push_back(island);
        }
    }
}

Polygons IslandAnchors::collect(const Layer &layer, const SupportParameters &params, const std::vector<Polygons> &blockers,
                                const std::vector<Polygons> &buildplate_covered, IslandAnchorLayer &sites) const
{
    const auto &lower = slices(*layer.lower_layer);
    const bool tree = is_tree(layer.object()->config().support_type);
    const double width = params.support_material_flow.scaled_width();
    Polygons new_contacts;
    const size_t id = layer.id();
    std::vector<const ExtrusionLoop *> isolated;
    for (const ExPolygon &island : layer.lslices)
        if (island.area() <= max_island_area * width * width && island.holes.empty() && !overlaps(lower, island))
            if (const auto *loop = first_wall(layer, island))
                isolated.push_back(loop);

    // With walls first, adjacent infill already has a perimeter to attach to.
    Polylines walls;
    const bool walls_first = !layer.object()->print()->config().is_infill_first;
    auto visit = [&](auto &self, const ExtrusionEntity &entity, bool filling) -> void {
        if (entity.is_collection()) {
            for (const auto *child : static_cast<const ExtrusionEntityCollection &>(entity).entities)
                self(self, *child, filling);
            return;
        }
        if (entity.role() == erIroning)
            return;
        const Polyline line = entity.as_polyline();
        if (line.points.size() < 2)
            return;
        auto wall = path_anchors(line, entity.is_loop() && !filling, width);
        if (wall.closed && std::find(isolated.begin(), isolated.end(), &entity) != isolated.end() &&
            get_extents(line).size().maxCoeff() <= max_wall_span * width) {
            for (size_t i = 0; i + 1 < line.points.size(); ++i)
                wall.seams.push_back({line.points[i], line.points[i]});
        }
        auto footprint_for = [&](const IslandAnchorWall::Candidate &tip) {
            const double radius = tree ? (tip.center - tip.seam).cast<double>().norm() + 0.5 * width : stem_radius * width;
            return disk(tip.center, radius);
        };
        auto blocked = [&](const IslandAnchorWall::Candidate &tip) {
            if (std::any_of(lower.begin(), lower.end(), [&](const auto &poly) { return poly.contains(tip.center); }))
                return true;
            const Polygons footprint{footprint_for(tip)};
            if (!intersection(lower, footprint).empty() ||
                (!blockers.empty() && !intersection(footprint, blockers[id]).empty()) ||
                (!buildplate_covered.empty() && !intersection(footprint, buildplate_covered[id]).empty()))
                return true;
            if (filling && walls_first && !intersection_pl(walls, footprint).empty())
                return true;
            return false;
        };
        auto &seams = wall.seams;
        auto &points = wall.points;
        for (auto *candidates : {&seams, &points}) {
            auto dst = candidates->begin();
            for (auto &tip : *candidates) {
                if (tree && !place_tree_contact(tip, layer, lower, width))
                    continue;
                if (!blocked(tip))
                    *dst++ = tip;
            }
            candidates->erase(dst, candidates->end());
        }
        if (points.empty() && seams.empty())
            return;
        if (wall.closed && layer.object()->config().seam_position == spRear && line.length() > 6. * width)
            std::stable_sort(points.begin(), points.end(), [](const auto &a, const auto &b) { return a.seam.y() > b.seam.y(); });
        if (!seams.empty())
            new_contacts.emplace_back(footprint_for(seams.front()));
        for (const auto &tip : points)
            new_contacts.emplace_back(footprint_for(tip));
        sites.walls.push_back(std::move(wall));
    };
    for (const LayerRegion *region : layer.regions()) {
        visit(visit, region->perimeters, false);
        if (walls_first)
            region->perimeters.collect_polylines(walls);
    }
    for (const LayerRegion *region : layer.regions())
        visit(visit, region->fills, true);
    if (tree) {
        if (!new_contacts.empty() && !blockers.empty())
            sites.keep_out = blockers[id];
    } else if (!new_contacts.empty()) {
        const double floor = layer.bottom_z() - layer.object()->slicing_parameters().gap_support_object;
        for (const Layer *below = layer.lower_layer; below && below->print_z > floor + EPSILON; below = below->lower_layer)
            polygons_append(sites.keep_out, to_polygons(slices(*below)));
        if (!sites.keep_out.empty())
            sites.keep_out = offset(union_(sites.keep_out), float(scale_(params.gap_xy)));
    }
    return new_contacts;
}

void IslandAnchorLayer::reuse_contacts(Layer &layer, const Polygons &paths)
{
    const auto printed = union_ex(paths);
    auto covered = [&](const IslandAnchorWall::Candidate &p) {
        return std::any_of(printed.begin(), printed.end(), [&](const ExPolygon &poly) { return poly.contains(p.seam); });
    };
    for (auto &wall : walls) {
        auto it = std::find_if(wall.seams.begin(), wall.seams.end(), covered);
        if (it != wall.seams.end()) {
            if (!std::all_of(wall.seams.begin(), wall.seams.end(), covered))
                layer.support_island_anchors.push_back(it->seam);
            wall.seams.clear();
            wall.closed = false;
        } else if (wall.closed && wall.seams.empty()) {
            // A supported turn can also be the start of a larger loop.
            auto point = std::find_if(wall.points.begin(), wall.points.end(), covered);
            if (point != wall.points.end()) {
                layer.support_island_anchors.push_back(point->seam);
                wall.closed = false;
            }
        }
        wall.points.erase(std::remove_if(wall.points.begin(), wall.points.end(), covered), wall.points.end());
    }
}

void IslandAnchorLayer::install(Layer &layer, const std::function<bool(const IslandAnchorWall::Candidate &)> &place) const
{
    for (const auto &wall : walls) {
        bool pinned = false;
        auto install = [&](const IslandAnchorWall::Candidate &candidate) {
            if (!place(candidate))
                return false;
            if (!pinned && wall.closed) {
                layer.support_island_anchors.push_back(candidate.seam);
                pinned = true;
            }
            return true;
        };
        for (const auto &candidate : wall.seams)
            if (install(candidate))
                break;
        for (const auto &candidate : wall.points)
            install(candidate);
    }
}

} // namespace Slic3r
