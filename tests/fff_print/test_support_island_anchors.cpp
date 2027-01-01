#include <catch2/catch.hpp>
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Support/SupportAnchors.hpp"
#include "libslic3r/Support/SupportParameters.hpp"

using namespace Slic3r;

static DynamicPrintConfig anchor_config()
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    REQUIRE_FALSE(config.opt_bool("support_anchor_small_islands"));
    config.set_num_filaments(2);
    config.set_key_value("filament_map", new ConfigOptionInts(std::vector<int>{1, 1}));
    config.set_key_value("filament_volume_map", new ConfigOptionInts(std::vector<int>{0, 0}));
    config.set_key_value("flush_volumes_matrix", new ConfigOptionFloats(std::vector<double>{0., 200., 200., 0.}));
    config.set_key_value("filament_diameter", new ConfigOptionFloats(std::vector<double>{1.75, 1.75}));
    config.set_key_value("filament_colour", new ConfigOptionStrings(std::vector<std::string>{"#FF0000", "#00FF00"}));
    config.set_key_value("filament_type", new ConfigOptionStrings(std::vector<std::string>{"PLA", "PETG"}));
    config.set_key_value("single_extruder_multi_material", new ConfigOptionBool(true));
    config.set_key_value("filament_is_support", new ConfigOptionBools{false, true});
    config.set_deserialize_strict({
        {"enable_support", "1"}, {"support_type", "normal(auto)"}, {"support_on_build_plate_only", "1"},
        {"support_filament", "1"}, {"support_interface_filament", "2"}, {"support_top_z_distance", "0"},
        {"support_interface_spacing", "0"}, {"support_interface_top_layers", "2"},
        {"layer_height", "0.2"}, {"initial_layer_print_height", "0.2"}, {"support_anchor_small_islands", "1"}
    });
    return config;
}

TEST_CASE("Automatic supports anchor unsupported extrusion paths", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    Model model;
    ModelObject *object = model.add_object();
    auto box = [object](double x, double z, double w, double h, ModelVolumeType kind = ModelVolumeType::MODEL_PART) {
        TriangleMesh mesh = make_cube(w, w, h);
        mesh.translate(float(x), 0.f, float(z));
        object->add_volume(std::move(mesh), kind);
    };
    bool zigzag = false;
    bool supported_end = false;
    SECTION("an open path has two independent ends and two turns on the last layer") { zigzag = true; }
    SECTION("a supported end leaves the other end and both turns independent") { zigzag = supported_end = true; }
    box(0., 0., 6., zigzag ? 6.2 : 10.);
    if (zigzag) {
        box(14., 6., 6., 0.2);
        if (supported_end)
            box(18.2, 0., 1.6, 6.);
    } else {
        box(9., 6., 1.6, 4.);
        box(14., 6., 6., 4.);
        box(19., 0., 1., 6.); // The neighboring overhang already rests on the model.
        box(0., 10., 20., 1.);
    }
    bool expect_anchor = false;
    size_t turns = 0;
    double turn_z = 6.2;
    auto add_taper = [&](float bottom) {
        TriangleMesh taper = make_prism(1.6f, 10.f - bottom, 6.f);
        taper.rotate_x(float(-PI / 2.));
        taper.translate(9.8f, 1.6f, 0.5f * (10.f + bottom));
        object->add_volume(std::move(taper));
        config.set_deserialize_strict({{"detect_overhang_wall", "1"}, {"seam_position", "back"}});
        expect_anchor = true;
    };
    SECTION("a tapered extension has a second anchor at its unsupported turn") {
        add_taper(6.2f);
        turns = 2;
    }
    SECTION("a blocker under the turn preserves the first anchor") {
        add_taper(6.2f);
        TriangleMesh blocker = make_cube(3., 5., 2.);
        blocker.translate(8.f, 2.5f, 5.f);
        object->add_volume(std::move(blocker), ModelVolumeType::SUPPORT_BLOCKER);
    }
    SECTION("an established island still needs support at a later turn") {
        add_taper(6.4f);
        turns = 1;
        turn_z = 6.4;
    }
    SECTION("a supported post and a broad overhang do not get an anchor") { expect_anchor = true; }
    SECTION("an unprintable tip below the first wall does not block the support") {
        box(9.75, 5.6, 0.06, 0.4);
        expect_anchor = true;
    }
    SECTION("off") { config.set_deserialize_strict({{"support_anchor_small_islands", "0"}}); }
    SECTION("respect a support blocker") { box(8., 4., 4., 4., ModelVolumeType::SUPPORT_BLOCKER); }
    SECTION("only the local tip crosses a nonzero contact gap") {
        config.set_deserialize_strict({{"support_top_z_distance", "0.2"}});
        expect_anchor = true;
    }
    SECTION("a single filament also needs a tip across a gap without interfaces") {
        config.set_deserialize_strict({{"support_top_z_distance", "0.4"}, {"support_interface_filament", "0"},
                                       {"support_interface_top_layers", "0"}, {"support_interface_bottom_layers", "0"}});
        expect_anchor = true;
    }
    SECTION("automatic filament and a continuous zero-gap interface already support the path") {
        config.set_deserialize_strict({{"support_interface_filament", "0"}});
    }
    SECTION("same filament interface") { config.set_deserialize_strict({{"support_interface_filament", "1"}}); }
    SECTION("sparse roof") { config.set_deserialize_strict({{"support_interface_spacing", "0.2"}}); expect_anchor = true; }

    SECTION("seam painting does not preclude a local anchor") {
        object->volumes[1]->seam_facets.set_triangle_from_string(0, "8");
        REQUIRE(object->is_seam_painted());
        expect_anchor = true;
    }
    SECTION("allow supports on the model") {
        config.set_deserialize_strict({{"support_on_build_plate_only", "0"}});
        expect_anchor = true;
    }
    SECTION("respect an ironed interface") { config.set_deserialize_strict({{"enable_support_ironing", "1"}}); expect_anchor = true; }
    SECTION("painting distinguishes model filaments from an interface-only slot") {
        config.set_deserialize_strict({{"support_filament", "0"}});
        SECTION("the interface filament is unused on the model") {
            object->volumes.front()->mmu_segmentation_facets.set_triangle_from_string(0, "4");
            expect_anchor = true;
        }
        SECTION("the interface filament also paints the model") {
            object->volumes.front()->mmu_segmentation_facets.set_triangle_from_string(0, "8");
        }
        REQUIRE(object->is_mm_painted());
    }
    SECTION("the automatic base is unambiguous for one model filament") {
        config.set_deserialize_strict({{"support_filament", "0"}});
        expect_anchor = true;
    }

    object->add_instance();
    object->ensure_on_bed();
    Print print;
    if (zigzag)
        config.set_deserialize_strict({{"support_anchor_small_islands", "0"}});
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    PrintObject &part = *print.get_object(0);
    if (zigzag) {
        Layer *layer = part.layers().back();
        REQUIRE(layer->print_z == Approx(6.2));
        const Point origin = get_extents(layer->lslices).max;
        const Points ends{origin + Point::new_scale(-5., -2.7), origin + Point::new_scale(-1., -3.4),
                          origin + Point::new_scale(-5., -4.1), origin + Point::new_scale(-1., -4.8)};
        // A change of extrusion role at the first turn must not split the path.
        ExtrusionPath first(erPerimeter, 0.08, 0.4f, 0.2f), next(erOverhangPerimeter, 0.08, 0.4f, 0.2f);
        first.polyline.points = {ends[0], ends[1]};
        next.polyline.points = {ends[1], ends[2], ends[3]};
        ExtrusionEntityCollection group;
        group.append(ExtrusionMultiPath(ExtrusionPaths{first, next}));
        layer->get_region(0)->perimeters.clear();
        layer->get_region(0)->perimeters.append(group);
        config.set_deserialize_strict({{"support_anchor_small_islands", "1"}});
        print.apply(model, config);
        print.process();
        const auto *support = part.get_support_layer_at_printz(6., EPSILON);
        REQUIRE(support != nullptr);
        const auto paths = support->support_fills.flatten();
        Polygons tips;
        for (const auto *path : paths.entities)
            if (path->role() == erSupportTransition)
                path->polygons_covered_by_width(tips, 0.f);
        for (size_t i = 0; i < ends.size(); ++i) {
            CAPTURE(i);
            const bool anchored = std::any_of(tips.begin(), tips.end(), [&](const Polygon &poly) { return poly.contains(ends[i]); });
            REQUIRE(anchored == !(supported_end && i == 3));
        }
        REQUIRE(layer->support_island_anchors.empty());
        return;
    }
    size_t count = 0;
    for (const Layer *layer : part.layers()) {
        for (const Point &point : layer->support_island_anchors) {
            ++count;
            const bool turn = turns && count >= 2;
            REQUIRE(layer->bottom_z() == Approx(turn ? turn_z : 6.));
            double z = layer->bottom_z();
            for (int i = 0; i < (turn ? 4 : 3); ++i) {
                bool covered = false;
                for (const SupportLayer *support : part.support_layers()) {
                    if (std::abs(support->print_z - z) > EPSILON)
                        continue;
                    z = support->bottom_z();
                    const auto paths = support->support_fills.flatten();
                    for (const auto *path : paths.entities) {
                        if (path->role() != erSupportTransition)
                            continue;
                        Polygons print_area;
                        path->polygons_covered_by_width(print_area, 0.f);
                        for (const Polygon &polygon : print_area)
                            covered |= polygon.contains(point);
                    }
                }
                REQUIRE(covered);
            }
        }
    }
    REQUIRE(count == size_t(expect_anchor) + turns);
    if (expect_anchor) {
        config.set_deserialize_strict({{"support_anchor_small_islands", "0"}});
        print.apply(model, config);
        print.process();
        for (const Layer *layer : print.objects().front()->layers())
            REQUIRE(layer->support_island_anchors.empty());
    }
}

TEST_CASE("Support ironing does not change the start of a partially supported wall", "[SupportIslandAnchor]")
{
    auto config = anchor_config();
    config.set_deserialize_strict({{"wall_loops", "1"}, {"support_style", "snug"}, {"support_interface_filament", "1"}});
    Model model;
    auto *object = model.add_object();
    for (float x : {0.f, 15.f}) {
        auto base = make_cube(4., 6., 8.);
        base.translate(x, 0.f, 0.f);
        object->add_volume(std::move(base));
    }
    auto island = make_cube(5., 6., 3.);
    island.translate(7.f, 0.f, 4.2f);
    object->add_volume(std::move(island));
    object->add_instance()->set_offset(Vec3d(82., 80., 0.));
    object->ensure_on_bed();

    auto starts = [&](bool iron) {
        config.set_deserialize_strict({{"enable_support_ironing", iron ? "1" : "0"}});
        Print print;
        print.auto_assign_extruders(object);
        print.apply(model, config);
        print.set_status_silent();
        print.set_no_check_flag(true);
        print.process();
        const auto *layer = print.get_object(0)->get_layer_at_printz(4.4, EPSILON);
        REQUIRE(layer != nullptr);
        return layer->support_island_anchors;
    };
    const Points plain = starts(false);
    REQUIRE(plain.size() == 1);
    CHECK(starts(true) == plain);
}

TEST_CASE("A post inside a loop need not touch its first wall", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    config.set_deserialize_strict({{"wall_loops", "1"}});
    Model model;
    ModelObject *object = model.add_object();
    auto post = make_cube(1., 1., 6.);
    post.translate(2.5f, 2.5f, 0.f);
    object->add_volume(std::move(post));
    auto top = make_cube(6., 6., 0.2);
    top.translate(0.f, 0.f, 6.f);
    object->add_volume(std::move(top));
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    const PrintObject &part = *print.get_object(0);
    const Layer &layer = *part.layers().back();
    REQUIRE(layer.lslices.size() == 1);
    REQUIRE(layer.lslices.front().overlaps(layer.lower_layer->lslices.front()));
    REQUIRE_FALSE(layer.support_island_anchors.empty());
}

TEST_CASE("Only unprinted outlines below a wall contact leave room for support", "[SupportIslandAnchor]")
{
    auto config = anchor_config();
    config.set_deserialize_strict({{"support_line_width", "0.42"}});
    bool extension = false;
    SECTION("an open extrusion protects both ends") {}
    SECTION("an outer turn after an inner wall clears an unprinted extension") { extension = true; }

    Model model;
    auto *object = model.add_object();
    object->add_volume(make_cube(extension ? 8. : 1., extension ? 4. : 1., 0.4));
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();

    PrintObject &part = *print.get_object(0);
    REQUIRE(part.layer_count() == 2);
    Layer &lower = *part.get_layer(0);
    REQUIRE(lower.lslices.size() == 1);
    const Point center = get_extents(lower.lslices.front()).center();
    auto point = [&](double x, double y) -> Point { return center + Point::new_scale(x, y); };
    auto *region = lower.get_region(0);
    region->perimeters.clear();
    region->thin_fills.clear();
    region->fills.clear();
    ExtrusionPath path(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    path.polyline.points = {point(-0.1, 0.), point(0.1, 0.)};
    region->perimeters.append(path);
    auto &above = lower.upper_layer->get_region(0)->perimeters;
    above.clear();
    if (extension) {
        ExtrusionEntityCollection group;
        path.polyline.points = {point(-2., -0.5), point(-1., -0.5), point(-1., 0.5), point(-2., 0.5), point(-2., -0.5)};
        group.append(ExtrusionLoop(path));
        path.polyline.points = {point(-3., -1.2), point(3., 0.), point(-3., 1.2), point(-3., -1.2)};
        group.append(ExtrusionLoop(path));
        above.append(group);
    } else {
        path.polyline.points = {point(-0.1, -0.1), point(0.1, -0.1), point(0.1, 0.1), point(-0.1, 0.1), point(-0.1, -0.1)};
        above.append(ExtrusionLoop(path));
    }

    IslandAnchors anchors;
    anchors.prepare(part, SupportParameters(part));
    const auto &obstacles = anchors.slices(lower);
    CHECK(Geometry::contains(obstacles, center));
    if (extension) {
        CHECK(Geometry::contains(lower.lslices, point(3., 0.)));
        CHECK_FALSE(Geometry::contains(obstacles, point(3., 0.)));
    } else
        CHECK(diff_ex(lower.lslices, obstacles).empty());
}

TEST_CASE("A short rounded reversal needs one contact across several vertices", "[SupportIslandAnchor]")
{
    const double width = scale_(0.42);
    auto pt = [](double x, double y) { return Point::new_scale(x, y); };
    Polyline path;
    path.points = {pt(0., 0.), pt(0.269, 0.174), pt(0.438, 0.374), pt(0.497, 0.480), pt(0.512, 0.586),
                   pt(0.450, 0.605), pt(0.223, 0.535), pt(-0.009, 0.370), pt(-0.174, 0.164),
                   pt(-0.223, -0.026), pt(-0.103, -0.031)};
    const Point tip = path.points[4];
    auto count_tip = [&](bool closed) {
        const auto wall = IslandAnchorWall::from_path(path, closed, width);
        return std::count_if(wall.points.begin(), wall.points.end(), [&](const auto &c) {
            return (c.seam - tip).template cast<double>().norm() < width / 4.;
        });
    };
    SECTION("a small closed loop can straddle its starting vertex") {
        for (int reverse = 0; reverse < 2; ++reverse) {
            for (size_t i = 0; i < path.points.size(); ++i) {
                CAPTURE(reverse, i);
                path.points.push_back(path.points.front());
                REQUIRE(count_tip(true) == 1);
                path.points.pop_back();
                std::rotate(path.points.begin(), path.points.begin() + 1, path.points.end());
            }
            std::reverse(path.points.begin(), path.points.end());
        }
    }
    SECTION("an open line keeps its endpoints") {
        REQUIRE(count_tip(false) == 1);
        const auto wall = IslandAnchorWall::from_path(path, false, width);
        REQUIRE(wall.points.front().seam == path.points.front());
        REQUIRE(wall.points[1].seam == path.points.back());
    }
    SECTION("a broad bend is not a tight turn") {
        for (auto &p : path.points)
            p *= 5;
        REQUIRE(IslandAnchorWall::from_path(path, false, width).points.size() == 2);
    }
    SECTION("opposite turns in a short S bend do not add up") {
        path.points = {pt(-1., 0.), pt(0., 0.), pt(0., 0.1), pt(1., 0.1)};
        REQUIRE(IslandAnchorWall::from_path(path, false, width).points.size() == 2);
    }
}

TEST_CASE("An island starts on a continuous run of support", "[SupportIslandAnchor]")
{
    auto point = [](double x, double y) { return Point::new_scale(x, y); };
    auto rect = [&](double x1, double y1, double x2, double y2) {
        return Polygon{point(x1, y1), point(x2, y1), point(x2, y2), point(x1, y2)};
    };
    IslandAnchorWall wall;
    const Point early = point(1., 0.), late = point(3., 0.);
    wall.bead_width = scale_(0.42);
    wall.perimeter.points = {point(0., 0.), early, late, point(4., 0.), point(4., 2.), point(0., 2.)};
    wall.seams = {{late, late}, {early, early}};
    ExPolygons lower{ExPolygon(rect(0., -0.2, 4., 0.2))};
    const double gap = scale_(0.06);
    SECTION("reuse leaves the seam free only when the entire loop is supported") {
        Model model;
        auto *object = model.add_object();
        object->add_volume(make_cube(2., 2., 1.));
        object->add_instance();
        Print print;
        print.apply(model, anchor_config());
        REQUIRE(print.objects().size() == 1);
        Layer *layer = print.get_object(0)->add_layer(0, 0.2, 0.2, 0.1);
        wall.closed = true;
        auto starts = [&](const Polygons &paths) {
            layer->support_island_anchors.clear();
            IslandAnchorLayer sites;
            sites.walls.push_back(wall);
            sites.reuse_contacts(*layer, paths);
            return layer->support_island_anchors;
        };

        // Both remaining candidates land on the strip, but the far wall does not.
        CHECK(starts(to_polygons(lower)) == Points{early});
        Polygons base{rect(-1., -1., 5., 3.)};
        CHECK(starts(base).empty());
        base.push_back(rect(3.8, 0.5, 4.2, 1.5));
        base.back().make_clockwise();
        CHECK(starts(base) == Points{early});
    }
    SECTION("prefer a longer supported run over the first matching vertex") {
        REQUIRE(wall.supported_seam(lower, gap) == early);
    }
    SECTION("do not move for a gain below the path resolution") {
        const Point near = point(2.99, 0.);
        wall.perimeter.points[1] = near;
        wall.seams[1] = {near, near};
        REQUIRE(wall.supported_seam(lower, gap, scale_(0.012)) == late);
        REQUIRE(wall.supported_seam(lower, gap, scale_(0.005)) == near);
    }
    SECTION("printing the loop in reverse reverses the best start") {
        wall.perimeter.reverse();
        REQUIRE(wall.supported_seam(lower, gap) == late);
    }
    SECTION("a hole between two supported vertices interrupts the run") {
        auto hole = rect(1.4, -0.1, 2., 0.1);
        hole.make_clockwise();
        lower.front().holes.push_back(hole);
        REQUIRE(wall.supported_seam(lower, gap) == late);
    }
    SECTION("a longer center run must not cut the bead contact short") {
        lower = {ExPolygon(rect(0.7, -0.2, 1.6, 0.2)), ExPolygon(rect(2.7, -0.2, 3.3, 0.2)),
                 ExPolygon(rect(3.4, 0.08, 4.2, 0.2))};
        REQUIRE(wall.supported_seam(lower, gap) == late);
    }
    SECTION("the clipped tail has to land on support too") {
        lower.front().contour = rect(0.97, -0.2, 4., 0.2);
        REQUIRE(wall.supported_seam(lower, gap) == late);
    }
    SECTION("a longer lead cannot come at the expense of the start") {
        lower.front().contour = rect(0.9, -0.2, 4., 0.2);
        REQUIRE(wall.supported_seam(lower, 0.) == late);
    }
    SECTION("a vertex lost to simplification cannot override the seam") {
        wall.seams[1].path_index = size_t(-1);
        REQUIRE(wall.supported_seam(lower, gap) == late);
    }
    SECTION("do not switch extrusion paths to get a longer landing") {
        wall.seams[1].path_index = 1;
        REQUIRE(wall.supported_seam(lower, gap) == late);
    }
    SECTION("no start without contact") {
        REQUIRE_FALSE(wall.supported_seam({}, gap).has_value());
    }
}
