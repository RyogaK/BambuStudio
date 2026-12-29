#include <catch2/catch.hpp>
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"

using namespace Slic3r;

TEST_CASE("Automatic supports anchor unsupported extrusion paths", "[SupportIslandAnchor]")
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
    config.option<ConfigOptionBools>("filament_is_support", true)->get_at(1) = true;
    config.set_deserialize_strict({
        {"enable_support", "1"}, {"support_type", "normal(auto)"}, {"support_on_build_plate_only", "1"},
        {"support_filament", "1"}, {"support_interface_filament", "2"}, {"support_top_z_distance", "0"},
        {"support_interface_spacing", "0"}, {"support_interface_top_layers", "2"},
        {"layer_height", "0.2"}, {"initial_layer_print_height", "0.2"}, {"support_anchor_small_islands", "1"}
    });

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
        box(0., 10., 20., 1.);
    }
    bool tree = false;
    bool expect_anchor = false;
    SECTION("a hybrid tree meets the start with the inside edge of a hollow branch") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"}});
    }
    SECTION("a large tree diameter keeps the contact local") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                       {"tree_support_tip_diameter", "5"}, {"tree_support_branch_diameter", "5"}});
    }
    SECTION("organic supports reach the start across a gap without an interface") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"},
                                       {"support_top_z_distance", "0.2"}, {"support_interface_top_layers", "0"},
                                       {"support_interface_filament", "1"}});
    }
    SECTION("an automatic tree respects a blocker") {
        tree = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}});
        box(7., 4., 6., 4., ModelVolumeType::SUPPORT_BLOCKER);
    }
    SECTION("manual trees do not acquire automatic tips") {
        tree = true;
        config.set_deserialize_strict({{"support_type", "tree(manual)"}});
    }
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
            if (tree) {
                const SupportLayer *support = part.get_support_layer_at_printz(z, EPSILON);
                REQUIRE(support != nullptr);
                const auto paths = support->support_fills.flatten();
                bool found = false;
                for (const auto *path : paths.entities) {
                    const Polyline line = path->as_polyline();
                    if (line.points.empty() || (point - point.projection_onto(line)).cast<double>().norm() > scale_(0.03))
                        continue;
                    REQUIRE(path->role() == erSupportTransition);
                    REQUIRE(line.first_point() == line.last_point());
                    const Point center = get_extents(line).center();
                    const auto *extrusion = dynamic_cast<const ExtrusionPath *>(path);
                    REQUIRE(extrusion != nullptr);
                    CHECK((point - center).cast<double>().norm() <= 2.5 * scale_(extrusion->width) + 2.);
                    const auto shell = union_ex(path->polygons_covered_by_width());
                    REQUIRE(shell.size() == 1);
                    CHECK(shell.front().contains(point));
                    CHECK_FALSE(shell.front().contains(center));
                    const auto island = std::find_if(layer->lslices.begin(), layer->lslices.end(),
                                                     [&](const ExPolygon &p) { return p.contains(point); });
                    REQUIRE(island != layer->lslices.end());
                    CHECK_FALSE(island->contains(center));
                    const auto *lower = part.get_support_layer_at_printz(support->bottom_z(), EPSILON);
                    REQUIRE(lower != nullptr);
                    Polygons below;
                    const auto lower_paths = lower->support_fills.flatten();
                    for (const auto *other : lower_paths.entities)
                        if (other->role() == erSupportTransition || other->role() == erSupportMaterial)
                            other->polygons_covered_by_width(below, 0.f);
                    CHECK_FALSE(intersection(shell, below).empty());
                    found = true;
                }
                REQUIRE(found);
                continue;
            }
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
