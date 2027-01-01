#include "SupportAnchors.hpp"
#include "SupportParameters.hpp"
#include "../ClipperUtils.hpp"
#include "../ExtrusionLoopSimplify.hpp"
#include "../Layer.hpp"
#include "../Print.hpp"

namespace Slic3r {
namespace {

// A compact turn can share a single contact with the other end of
// the path. This length is local to turn placement, never island eligibility.
constexpr double short_loop_length = 4. * IslandAnchors::stem_radius;

bool can_anchor_islands(const PrintObject &object)
{
    const auto &cfg = object.config();
    if (!cfg.support_anchor_small_islands || !cfg.enable_support || !is_auto(cfg.support_type) ||
        object.slicing_parameters().has_raft() || multi_nozzle_diameter_mode_enabled(object.print()->full_print_config()))
        return false;

    const Print &print = *object.print();
    const auto &config = print.config();
    // Read the resolved regions, including painted and height-specific
    // assignments, without populating model caches on support worker threads.
    const bool has_brim = print.has_brim();
    std::vector<unsigned int> filaments;
    for (const PrintObject *part : print.objects()) {
        if (part != &object && cfg.support_filament != 0)
            continue;
        if (part->get_shared_object())
            continue;
        // MMU painting reserves a region for every filament, including
        // interface-only slots. Check which regions the sliced model uses.
        const auto layers = part->layers();
        const bool painted = !layers.empty() && part->is_mm_painted();
        for (const PrintRegion &region : part->all_regions()) {
            if (painted && std::none_of(layers.begin(), layers.end(), [&](const Layer *layer) {
                    const LayerRegion *lr = layer->get_region(region.print_object_region_id());
                    return !lr->slices.empty() || lr->has_extrusions();
                }))
                continue;
            PrintRegion::collect_object_printing_extruders(config, region.config(), has_brim, filaments);
        }
    }
    if (filaments.empty())
        return false;

    const auto &types = config.filament_type.values;
    const unsigned int model = filaments.front();
    if (model >= types.size() || types[model].empty())
        return false;
    const auto compatible = [&](unsigned int id) {
        return id < types.size() && types[id] == types[model] &&
               !config.filament_is_support.get_at(id) && !config.filament_soluble.get_at(id) &&
               !config.filament_is_mixed.get_at(id);
    };
    if (!std::all_of(filaments.begin(), filaments.end(), compatible))
        return false;

    const auto changes = print.model().get_curr_plate_custom_gcodes();
    if (changes.mode == CustomGCode::MultiAsSingle)
        for (const auto &change : CustomGCode::custom_tool_changes_up_to(
                 changes, config.filament_diameter.size(), object.slicing_parameters().object_print_z_max))
            if (change.second && !compatible(change.second - 1))
                return false;

    if (cfg.support_filament != 0)
        return compatible(cfg.support_filament.value - 1);

    // An automatic base may reuse another object's tools. A dedicated
    // interface is allowed to differ from the material used for the tips.
    for (const PrintObject *part : print.objects()) {
        if (!part->has_support_material())
            continue;
        const auto &other = part->config();
        for (int slot : {other.support_filament.value, other.support_interface_filament.value})
            if (slot > 0 && !(cfg.support_interface_not_for_body && slot == cfg.support_interface_filament.value) &&
                !compatible(slot - 1))
                return false;
    }
    return true;
}

} // namespace

Polygon IslandAnchors::disk(const Point &point, double radius)
{
    Polygon disk = make_circle_num_segments(radius, 24);
    disk.translate(point);
    return disk;
}

IslandAnchorWall IslandAnchorWall::from_path(const Polyline &path, bool loop, double width)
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
            wall.points.back().endpoint = true;
        }
    }
    auto add_turn = [&](size_t i) {
        const Vec2d a = (p[i == 0 ? n - 1 : i - 1] - p[i]).cast<double>().normalized();
        const Vec2d b = (p[i + 1] - p[i]).cast<double>().normalized();
        const Point inset = ((a + b).normalized() * (0.5 * width)).cast<coord_t>();
        wall.points.push_back({p[i], p[i] + inset});
    };
    // A reversal can be split across several short edges, including at changes
    // of speed or extrusion role. Accumulate same-direction turns over at most
    // one line width, and place the contact halfway through the change in heading.
    const double length = ring ? path.length() : 0.;
    const bool rounded = n >= 4 && (!ring || length > 2. * width);
    // One width back from the turn, the returning centerline must
    // deviate by less than half a width (sin(30 degrees) = 1/2).
    constexpr double reversal = 5. * PI / 6.;
    struct Turn { size_t index; double distance, angle; };
    std::vector<Turn> turns;
    size_t first = 0;
    double distance = 0., sweep = 0.;
    auto reset = [&] { turns.clear(); first = 0; sweep = 0.; };
    // Finish a bend across the join, stopping before the first consumed vertex.
    size_t stop = ring ? 2 * n - 1 : n - 1;
    for (size_t i = ring ? 0 : 1; i < stop; ++i) {
        const size_t k = i % n;
        const Vec2d in  = (p[k] - p[k == 0 ? n - 1 : k - 1]).cast<double>();
        const Vec2d out = (p[k + 1] - p[k]).cast<double>();
        distance += in.norm();
        while (first < turns.size() && distance - turns[first].distance > width)
            sweep -= turns[first++].angle;
        if (first == turns.size())
            reset();
        if (i >= n && turns.empty())
            break;
        const double angle = std::atan2(in.x() * out.y() - in.y() * out.x(), in.dot(out));
        if (std::abs(angle) > reversal) {
            if (i < n)
                add_turn(k);
            reset();
            continue;
        }
        if (!rounded || angle == 0.)
            continue;
        if (angle * sweep < 0.) {
            if (i >= n)
                break;
            reset();
        }
        turns.push_back({k, distance, angle});
        sweep += angle;
        if (std::abs(sweep) <= reversal)
            continue;

        stop = std::min(stop, n + turns[first].index);
        double remaining = 0.5 * std::abs(sweep);
        while (first + 1 < turns.size() && remaining > std::abs(turns[first].angle))
            remaining -= std::abs(turns[first++].angle);
        add_turn(turns[first].index);
        reset();
    }
    if (ring && length <= short_loop_length * width) {
        const Point center = get_extents(path).center();
        auto closest = std::min_element(p.begin(), p.end(), [&](const Point &a, const Point &b) {
            return (a - center).cast<double>().squaredNorm() < (b - center).cast<double>().squaredNorm();
        });
        if ((*closest - center).cast<double>().norm() < IslandAnchors::tip_radius * width)
            wall.points.insert(wall.points.begin(), {*closest, center});
    }
    return wall;
}

namespace {

double seam_clip(const PrintObject &object)
{
    return scale_(primary_nozzle_diameter(object.print()->full_print_config())) * (object.config().seam_gap.value / 100.);
}

// Only clear an obstacle if the loop cannot survive ordinary seam clipping.
// Scarf seams and spiral mode may retain an otherwise disappearing loop.
double discarded_loop_limit(const PrintObject &object)
{
    const auto &config = object.print()->config();
    return config.spiral_mode || config.has_scarf_joint_seam ? 0. : seam_clip(object);
}

void collect_printed_walls(const ExtrusionEntity &entity, double limit, Polylines &walls)
{
    if (entity.is_collection()) {
        for (const auto *child : static_cast<const ExtrusionEntityCollection &>(entity).entities)
            collect_printed_walls(*child, limit, walls);
    } else if (!entity.is_loop() || entity.length() > limit)
        entity.collect_polylines(walls);
}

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

ExtrusionLoop printable_loop(ExtrusionLoop loop, const PrintConfig &config)
{
    simplify_extrusion_loop(loop, config);
    if (config.print_in_clockwise)
        loop.make_clockwise();
    else
        loop.make_counter_clockwise();
    return loop;
}

// In a narrow recess an outer loop may touch the previous extrusion only
// at one end, even though the whole loop lies inside the lower mesh slice.
// Rank starts by the overlap of their two extrusion widths. An empty gap
// cannot serve as an anchor, and a fully supported loop keeps its own seam.
std::optional<Point> partial_model_contact(const ExtrusionLoop &loop, const Layer &lower)
{
    if ((loop.loop_role() & elrPerimeterHole) ||
        (loop.role() != erExternalPerimeter && loop.role() != erOverhangPerimeter))
        return {};

    struct Start { Point point; double radius, overlap; };
    std::vector<Start> starts;
    BoundingBox box;
    for (const auto &path : loop.paths) {
        const double radius = 0.5 * scale_(path.width);
        for (size_t i = 0; i + 1 < path.polyline.points.size(); ++i) {
            const Point &p = path.polyline.points[i];
            starts.push_back({p, radius, 0.});
            const Point r{coord_t(radius), coord_t(radius)};
            box.merge(p - r);
            box.merge(p + r);
        }
    }
    if (starts.empty())
        return {};

    // G-code clips a nozzle-relative gap off the end of a closed path.
    // A loop shorter than that gap can disappear before its first extrusion.
    const auto &object = *lower.object();
    const double clip = seam_clip(object);
    std::vector<const ExtrusionPath *> nearby;
    auto measure = [&](const ExtrusionPath &path) {
        if (path.role() == erIroning || path.is_force_no_extrusion() || path.polyline.points.size() < 2 || path.width <= 0.)
            return;
        const double radius = 0.5 * scale_(path.width);
        if (!get_extents(path.polyline).inflated(coord_t(radius)).overlap(box))
            return;
        nearby.push_back(&path);
        for (Start &start : starts) {
            const Point nearest = start.point.projection_onto(path.polyline);
            const double distance = (start.point - nearest).cast<double>().norm();
            start.overlap = std::max(start.overlap, start.radius + radius - distance);
        }
    };
    auto visit = [&](auto &self, const ExtrusionEntity &entity) -> void {
        if (entity.is_collection()) {
            for (const auto *child : static_cast<const ExtrusionEntityCollection &>(entity).entities)
                self(self, *child);
        } else if (entity.is_loop()) {
            if (entity.length() <= clip)
                return;
            for (const auto &path : static_cast<const ExtrusionLoop &>(entity).paths)
                measure(path);
        } else if (const auto *multi = dynamic_cast<const ExtrusionMultiPath *>(&entity)) {
            for (const auto &path : multi->paths)
                measure(path);
        } else if (const auto *path = dynamic_cast<const ExtrusionPath *>(&entity))
            measure(*path);
    };
    for (const LayerRegion *region : lower.regions()) {
        visit(visit, region->perimeters);
        visit(visit, region->fills);
        visit(visit, region->thin_fills);
    }
    const auto [worst, best] = std::minmax_element(starts.begin(), starts.end(),
        [](const Start &a, const Start &b) { return a.overlap < b.overlap; });
    if (worst->overlap > 0. || best->overlap <= 0.)
        return {};

    // For equal-depth starts on a single bead, follow the underlying line
    // rather than immediately crossing its edge. Keep the deepest start as
    // the reference, including its clipped end.
    if (loop.paths.size() == 1) {
        IslandAnchorWall wall;
        wall.seams.push_back({best->point, best->point});
        for (const Start &start : starts)
            if (start.point != best->point && start.overlap + SCALED_EPSILON >= best->overlap && start.overlap > 0.)
                wall.seams.push_back({start.point, start.point});
        if (wall.seams.size() > 1) {
            wall.perimeter = loop.polygon();
            wall.bead_width = 2. * best->radius;
            const bool edge_only = best->overlap <= best->radius;
            Polygons ground;
            for (const auto *path : nearby) {
                const double radius = 0.5 * scale_(path->width) + (edge_only ? best->radius : 0.);
                append(ground, offset(path->polyline, radius, ClipperLib::jtRound, scale_(0.001), ClipperLib::etOpenRound));
            }
            if (auto start = wall.supported_seam(union_ex(ground), clip, scaled<double>(object.print()->config().resolution.value), edge_only))
                return start;
        }
    }
    return best->point;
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
    const double limit = discarded_loop_limit(object);
    m_printed_slices.resize(object.layer_count());
    for (const Layer *layer : object.layers()) {
        if (object.print()->canceled())
            return;
        Points turns;
        if (layer->upper_layer)
            for (const auto &next : layer->upper_layer->lslices)
                if (const auto *loop = first_wall(*layer->upper_layer, next))
                    for (const auto &point : IslandAnchorWall::from_path(loop->as_polyline(), true, width).points)
                        turns.push_back(point.seam);
        std::optional<Polylines> paths;
        std::vector<BoundingBox> path_boxes;
        auto &printed = m_printed_slices[layer->id()];
        for (size_t i = 0; i < layer->lslices.size(); ++i) {
            const ExPolygon &island = layer->lslices[i];
            const auto *wall = first_wall(*layer, island);
            const BoundingBox box = get_extents(island).inflated(coord_t(width));
            const bool near_turn = std::any_of(turns.begin(), turns.end(), [&](const Point &p) { return box.contains(p); });
            // A surviving wall proves there is an extrusion. Only look at
            // individual paths for ambiguous outlines or near an upper turn.
            if (!wall || wall->length() <= limit || near_turn) {
                if (!paths) {
                    paths.emplace();
                    for (const LayerRegion *region : layer->regions()) {
                        collect_printed_walls(region->perimeters, limit, *paths);
                        region->fills.collect_polylines(*paths);
                        region->thin_fills.collect_polylines(*paths);
                    }
                    path_boxes.reserve(paths->size());
                    for (const Polyline &path : *paths)
                        path_boxes.push_back(get_extents(path));
                }
                const Polygons margin = offset(ExPolygons{island}, width * 0.5);
                Polylines nearby;
                for (size_t j = 0; j < paths->size(); ++j)
                    if (box.overlap(path_boxes[j]) && !intersection_pl((*paths)[j], margin).empty())
                        nearby.push_back((*paths)[j]);
                if (nearby.empty()) {
                    if (!printed)
                        printed = std::make_shared<ExPolygons>(layer->lslices.begin(), layer->lslices.begin() + i);
                    continue;
                }
                // An island may be printable at one end and taper to an unprinted
                // sliver at the other. Only clear a sliver under an overhanging turn.
                if (near_turn) {
                    Polygons probes;
                    for (const Point &turn : turns)
                        if (box.contains(turn))
                            probes.push_back(disk(turn, (max_rim_radius + 0.5) * width + scale_(params.gap_xy)));
                    // Keep holes and sparse interiors intact outside the tip.
                    const Polygons empty = diff(union_(probes), offset(nearby, float(2. * width)));
                    if (!intersection(ExPolygons{island}, empty).empty()) {
                        if (!printed)
                            printed = std::make_shared<ExPolygons>(layer->lslices.begin(), layer->lslices.begin() + i);
                        append(*printed, diff_ex(ExPolygons{island}, empty));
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
    const double limit = discarded_loop_limit(*layer.object());
    const bool tree = is_tree(layer.object()->config().support_type);
    const double width = params.support_material_flow.scaled_width();
    Polygons new_contacts;
    const size_t id = layer.id();
    std::vector<const ExtrusionLoop *> isolated;
    sites.floating_islands.reserve(layer.lslices.size());
    sites.lower_slices = m_printed_slices[layer.lower_layer->id()];
    const auto &boxes = layer.lower_layer->lslices_bboxes;
    for (size_t i = 0; i < layer.lslices.size(); ++i) {
        const ExPolygon &island = layer.lslices[i];
        const BoundingBox box = i < layer.lslices_bboxes.size() ? layer.lslices_bboxes[i] : get_extents(island);
        bool floating = true;
        for (size_t j = 0; j < lower.size(); ++j) {
            if (!sites.lower_slices && j < boxes.size() && !box.overlap(boxes[j]))
                continue;
            if (lower[j].overlaps(island)) {
                floating = false;
                break;
            }
        }
        sites.floating_islands.push_back(floating);
        if (floating)
            if (const auto *loop = first_wall(layer, island))
                isolated.push_back(loop);
    }

    // With walls first, adjacent infill already has a perimeter to attach to.
    Polylines walls;
    const bool walls_first = !layer.object()->print()->config().is_infill_first;
    auto visit = [&](auto &self, const ExtrusionEntity &entity, bool filling) -> void {
        if (entity.is_collection()) {
            for (const auto *child : static_cast<const ExtrusionEntityCollection &>(entity).entities)
                self(self, *child, filling);
            return;
        }
        if (entity.role() == erIroning || (!filling && entity.is_loop() && entity.length() <= limit))
            return;
        const Polyline line = entity.as_polyline();
        if (line.points.size() < 2)
            return;
        auto wall = IslandAnchorWall::from_path(line, entity.is_loop() && !filling, width);
        wall.infill = filling;
        if (wall.closed && std::find(isolated.begin(), isolated.end(), &entity) != isolated.end()) {
            // Use the unmodified wall to seed the supports. Rank starts on
            // a copy with the same simplification and direction as the G-code.
            const auto loop = printable_loop(static_cast<const ExtrusionLoop &>(entity), layer.object()->print()->config());
            wall.perimeter = loop.polygon();
            wall.bead_width = scale_(loop.paths.front().width);
            for (size_t i = 0; i + 1 < line.points.size(); ++i) {
                const Point &point = line.points[i];
                size_t index = 0;
                for (const auto &path : loop.paths) {
                    const Points &vertices = path.polyline.points;
                    if (vertices.size() > 1 && std::find(vertices.begin(), vertices.end() - 1, point) != vertices.end() - 1)
                        break;
                    ++index;
                }
                wall.seams.push_back({point, point, index == loop.paths.size() ? size_t(-1) : index});
            }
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
                if (blocked(tip)) {
                    // A blocked outward normal does not rule out a tip coming
                    // from the side. Only defer wall contacts, never infill.
                    if (!tree || filling || !buildplate_covered.empty())
                        continue;
                    const Polygons core{disk(tip.seam, 0.5 * width)};
                    if (!intersection(lower, core).empty() ||
                        (!blockers.empty() && !intersection(core, blockers[id]).empty()))
                        continue;
                    tip.needs_rotation = true;
                }
                *dst++ = tip;
            }
            candidates->erase(dst, candidates->end());
        }
        // Keep a real model contact if all nominal tips are blocked.
        // A speculative direction must not suppress this fallback.
        const auto deferred = [](const auto &candidate) { return candidate.needs_rotation; };
        if (wall.closed && line.length() <= 2. * width && std::all_of(points.begin(), points.end(), deferred) &&
            std::all_of(seams.begin(), seams.end(), deferred)) {
            const auto loop = printable_loop(static_cast<const ExtrusionLoop &>(entity), layer.object()->print()->config());
            if (auto start = partial_model_contact(loop, *layer.lower_layer)) {
                sites.model_seams.push_back(*start);
                return;
            }
        }
        if (points.empty() && seams.empty())
            return;
        if (wall.closed && layer.object()->config().seam_position == spRear && line.length() > short_loop_length * width)
            std::stable_sort(points.begin(), points.end(), [](const auto &a, const auto &b) { return a.seam.y() > b.seam.y(); });
        if (!tree) {
            if (!seams.empty())
                new_contacts.emplace_back(footprint_for(seams.front()));
            for (const auto &tip : points)
                new_contacts.emplace_back(footprint_for(tip));
        }
        sites.walls.push_back(std::move(wall));
    };
    for (const LayerRegion *region : layer.regions()) {
        visit(visit, region->perimeters, false);
        if (walls_first)
            collect_printed_walls(region->perimeters, limit, walls);
    }
    for (const LayerRegion *region : layer.regions())
        visit(visit, region->fills, true);
    if (tree) {
        if (!sites.walls.empty() && !blockers.empty())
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

namespace {

// Follow the center of the actual line only as far as the first gap. A wall
// may cross a hole and land on the same support again between two vertices.
double supported_prefix(const Polyline &path, const ExPolygon &support)
{
    double length = 0.;
    for (size_t i = 1; i < path.points.size(); ++i) {
        const Line edge(path.points[i - 1], path.points[i]);
        double first = std::numeric_limits<double>::infinity();
        for (size_t j = 0; j < support.num_contours(); ++j) {
            Point hit;
            if (support.contour_or_hole(j).first_intersection(edge, &hit))
                first = std::min(first, (hit - edge.a).cast<double>().norm());
        }
        if (std::isfinite(first))
            return length + first;
        length += edge.length();
    }
    return length;
}

} // namespace

std::optional<Point> IslandAnchorWall::supported_seam(const ExPolygons &printed, double gap, double resolution, bool edge_only) const
{
    auto contact = [](const ExPolygons &areas, const Point &point) -> const ExPolygon * {
        for (const ExPolygon &poly : areas)
            if (poly.contains(point))
                return &poly;
        return nullptr;
    };
    // Dilation tests whether any part of the bead still touches the base.
    // Only compute it locally when there are two competing starts.
    std::optional<ExPolygons> reach;
    auto edge_lead = [&](const Polyline &path) {
        if (!reach) {
            const auto bounds = get_extents(perimeter).inflated(coord_t(bead_width));
            const auto local = intersection_ex(printed, Polygons{bounds.polygon()});
            reach = offset_ex(local, 0.5 * bead_width, ClipperLib::jtRound, scale_(0.001));
        }
        const auto *base = contact(*reach, path.first_point());
        return base ? supported_prefix(path, *base) : 0.;
    };
    std::optional<Point> best;
    std::optional<Polyline> original;
    double min_edge_lead = 0.;
    size_t original_path = 0;
    double required_lead = 0., start_margin = 0., end_margin = 0.;
    for (const auto &candidate : seams) {
        // Stay on the same extrusion path to preserve the starting role and speed.
        if (candidate.path_index == size_t(-1) || (best && candidate.path_index != original_path))
            continue;
        const Point &start = candidate.seam;
        const ExPolygon *support = contact(printed, start);
        if (!support)
            continue;
        Polyline path = perimeter.split_at_vertex(start);
        path.clip_end(gap);
        if (path.points.size() < 2)
            continue;
        const Point &end = path.last_point();
        const ExPolygon *tail = contact(printed, end);
        const double head_depth = (start - support->point_projection(start)).cast<double>().norm();
        const double tail_depth = tail ? (end - tail->point_projection(end)).cast<double>().norm() : -1.;
        // Prefer a quarter-width margin on each side of the centerline.
        // A narrower contact must retain its original margin at both ends.
        if (best && (head_depth < start_margin || tail_depth < end_margin))
            continue;
        const double length = supported_prefix(path, *support);
        if (!best) {
            original_path = candidate.path_index;
            start_margin = std::min(head_depth, 0.25 * bead_width);
            end_margin = std::min(tail_depth, 0.25 * bead_width);
            original = std::move(path);
            // A gain smaller than the simplification tolerance can vanish
            // when the support paths are simplified for output.
            required_lead = length + resolution;
        } else {
            if (length <= required_lead + SCALED_EPSILON)
                continue;
            if (!edge_only) {
                if (!reach)
                    min_edge_lead = edge_lead(*original);
                if (edge_lead(path) + SCALED_EPSILON < min_edge_lead)
                    continue;
            }
            required_lead = length;
        }
        best = start;
    }
    return best;
}

// Support generators may rebuild their layers between detection and emission.
void IslandAnchorLayer::apply_model_contacts(Layer &layer)
{
    layer.floating_islands = std::move(floating_islands);
    layer.anchor_lower_slices = std::move(lower_slices);
    if (!model_seams.empty())
        layer.support_island_anchors = std::move(model_seams);
}

void IslandAnchorLayer::reuse_contacts(Layer &layer, const Polygons &paths)
{
    const auto printed = union_ex(paths);
    const double resolution = scaled<double>(layer.object()->print()->config().resolution.value);
    const double gap = seam_clip(*layer.object());
    auto covered = [&](const IslandAnchorWall::Candidate &p) {
        return std::any_of(printed.begin(), printed.end(), [&](const ExPolygon &poly) { return poly.contains(p.seam); });
    };
    // Clearance can leave seam candidates on just one side of a loop.
    // Leave the seam free only if the entire printable path has support.
    auto fully_supported = [&](const Polygon &perimeter) {
        return !perimeter.empty() && std::any_of(printed.begin(), printed.end(), [&](const ExPolygon &base) {
            return base.contains(perimeter.first_point()) && base.contains(perimeter.split_at_first_point());
        });
    };
    for (auto &wall : walls) {
        if (!wall.seams.empty() && fully_supported(wall.perimeter)) {
            wall.seams.clear();
            wall.closed = false;
        } else if (const auto start = wall.supported_seam(printed, gap, resolution)) {
            layer.support_island_anchors.push_back(*start);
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
        wall.points.erase(std::remove_if(wall.points.begin(), wall.points.end(), [&](const auto &point) {
            if (!covered(point))
                return false;
            if (point.endpoint)
                layer.support_path_starts.push_back(point.seam);
            return true;
        }), wall.points.end());
    }
}

void IslandAnchorLayer::install(Layer &layer, const std::function<bool(const IslandAnchorWall::Candidate &)> &place) const
{
    for (const auto &wall : walls) {
        bool pinned = false;
        auto install = [&](const IslandAnchorWall::Candidate &candidate) {
            if (!place(candidate))
                return false;
            if (candidate.endpoint)
                layer.support_path_starts.push_back(candidate.seam);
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
