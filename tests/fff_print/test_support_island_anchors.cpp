#include <catch2/catch.hpp>
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"

using namespace Slic3r;

TEST_CASE("Normal supports anchor the first walls of a small isolated island", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    REQUIRE_FALSE(config.opt_bool("support_anchor_small_islands"));
    config.set_num_filaments(2);
    config.set_key_value("filament_map", new ConfigOptionInts(std::vector<int>{1, 1}));
    config.set_key_value("filament_volume_map", new ConfigOptionInts(std::vector<int>{0, 0}));
    config.set_key_value("flush_volumes_matrix", new ConfigOptionFloats(std::vector<double>{0., 200., 200., 0.}));
    config.set_key_value("filament_diameter", new ConfigOptionFloats(std::vector<double>{1.75, 1.75}));
    config.set_key_value("filament_colour", new ConfigOptionStrings(std::vector<std::string>{"#FF0000", "#00FF00"}));
    config.set_key_value("filament_type", new ConfigOptionStrings(std::vector<std::string>{"PLA", "PLA-S"}));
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
    box(0., 0., 6., 10.);
    box(9., 6., 1.6, 4.);
    box(14., 6., 6., 4.);
    box(0., 10., 20., 1.);
    bool expect_anchor = false;
    bool expect_turn = false;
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
        expect_turn = true;
    }
    SECTION("a blocker under the turn preserves the first anchor") {
        add_taper(6.2f);
        TriangleMesh blocker = make_cube(3., 5., 2.);
        blocker.translate(8.f, 2.5f, 5.f);
        object->add_volume(std::move(blocker), ModelVolumeType::SUPPORT_BLOCKER);
    }
    SECTION("a later extension of an established island is left alone") { add_taper(6.4f); }
    SECTION("a supported post and a broad overhang do not get an anchor") { expect_anchor = true; }
    SECTION("an unprintable tip below the first wall does not block the support") {
        box(9.75, 5.6, 0.06, 0.4);
        expect_anchor = true;
    }
    SECTION("off") { config.set_deserialize_strict({{"support_anchor_small_islands", "0"}}); }
    SECTION("respect a support blocker") { box(8., 4., 4., 4., ModelVolumeType::SUPPORT_BLOCKER); }
    SECTION("respect a nonzero contact gap") { config.set_deserialize_strict({{"support_top_z_distance", "0.2"}}); }
    SECTION("same filament interface") { config.set_deserialize_strict({{"support_interface_filament", "1"}}); }
    SECTION("sparse roof") { config.set_deserialize_strict({{"support_interface_spacing", "0.2"}}); }

    SECTION("allow supports on the model") {
        config.set_deserialize_strict({{"support_on_build_plate_only", "0"}});
        expect_anchor = true;
    }
    SECTION("respect an ironed interface") { config.set_deserialize_strict({{"enable_support_ironing", "1"}}); }
    SECTION("the automatic base is unambiguous for one model filament") {
        config.set_deserialize_strict({{"support_filament", "0"}});
        expect_anchor = true;
    }

    object->add_instance();
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    const PrintObject &part = *print.objects().front();
    size_t count = 0;
    for (const Layer *layer : part.layers()) {
        for (const Point &point : layer->support_island_anchors) {
            ++count;
            const bool turn = expect_turn && count == 2;
            REQUIRE(layer->bottom_z() == Approx(turn ? 6.2 : 6.));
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
    REQUIRE(count == size_t(expect_anchor) + size_t(expect_turn));
    if (expect_anchor) {
        config.set_deserialize_strict({{"support_anchor_small_islands", "0"}});
        print.apply(model, config);
        print.process();
        for (const Layer *layer : print.objects().front()->layers())
            REQUIRE(layer->support_island_anchors.empty());
    }
}
