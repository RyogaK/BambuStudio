#include <boost/filesystem.hpp>
#include <fstream>
#include <set>
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include <catch2/catch.hpp>
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/GCode/AnchoredStart.hpp"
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
    REQUIRE(config.opt_bool("support_anchor_limit_speed"));
    REQUIRE(config.opt_bool("support_anchor_limit_acceleration"));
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
    bool tree = false;
    bool check_tree_gap = false;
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
    SECTION("a hollow organic tip crosses a same-filament roof to reach the branch") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"},
                                       {"support_top_z_distance", "0.2"}, {"support_interface_filament", "1"}});
    }
    SECTION("an organic tip crosses two gap layers") {
        tree = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"},
                                       {"layer_height", "0.1"}, {"support_top_z_distance", "0.2"},
                                       {"support_line_width", "0.42"}, {"tree_support_tip_diameter", "0.8"},
                                       {"wall_loops", "1"}, {"outer_wall_line_width", "0.55"},
                                       {"tree_support_branch_angle", "20"}, {"tree_support_branch_diameter", "1.6"},
                                       {"support_interface_filament", "1"}});
        SECTION("the overhang leaves a path to the plate") { expect_anchor = true; }
        SECTION("a blocker in the lower gap layer prevents the tip") {
            box(7., 5.8, 6., 0.1, ModelVolumeType::SUPPORT_BLOCKER);
        }
    }
    SECTION("organic supports reach the start across a gap without an interface") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"},
                                       {"support_top_z_distance", "0.2"}, {"support_interface_top_layers", "0"},
                                       {"support_interface_filament", "1"}});
    }
    SECTION("a double-wall organic tree reaches a seam through a zero-gap interface") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"},
                                       {"tree_support_wall_count", "2"}, {"tree_support_branch_diameter", "3"},
                                       {"tree_support_branch_distance", "3"}, {"tree_support_tip_diameter", "1"}});
    }
    SECTION("a bare hybrid branch supports the seam even with no top gap") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                       {"support_interface_top_layers", "0"}, {"support_interface_filament", "1"}});
    }
    SECTION("a sparse same-material roof does not preclude a tree contact") {
        tree = expect_anchor = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                       {"support_interface_spacing", "0.5"}, {"support_interface_filament", "1"}});
    }
    SECTION("a direct hybrid tip can share a layer with a two-layer virtual gap") {
        tree = expect_anchor = check_tree_gap = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                       {"support_top_z_distance", "0.4"}, {"independent_support_layer_height", "1"}});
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

    bool multicolor = false;
    bool change_material = false;
    bool add_foreign_object = false;
    auto add_second_object = [&]() {
        ModelObject *other = model.add_object();
        other->add_volume(make_cube(3., 3., 3.));
        other->config.set_key_value("extruder", new ConfigOptionInt(2));
        other->add_instance()->set_offset(Vec3d(50., 50., 0.));
        other->ensure_on_bed();
    };
    SECTION("only one model material is eligible for direct contacts") {
        tree = true;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"},
                                       {"support_interface_filament", "0"}, {"support_top_z_distance", "0.2"}});
        config.option<ConfigOptionBools>("filament_is_support")->get_at(1) = false;
        SECTION("two colors of one material on the same object") {
            multicolor = expect_anchor = true;
            object->volumes[1]->config.set_key_value("extruder", new ConfigOptionInt(2));
            config.option<ConfigOptionStrings>("filament_type")->values[1] = "PLA";
            SECTION("the fixed base keeps its own color") { change_material = true; }
            SECTION("automatic base") { config.set_deserialize_strict({{"support_filament", "0"}}); }
            SECTION("normal support also accepts a different color") {
                tree = false;
                config.set_deserialize_strict({{"support_type", "normal(auto)"}, {"support_style", "default"}});
            }
            SECTION("two PETG colors also qualify") {
                config.option<ConfigOptionStrings>("filament_type")->values[0] = "PETG";
                config.option<ConfigOptionStrings>("filament_type")->values[1] = "PETG";
            }
            SECTION("a third filament is available") {
                config.set_num_filaments(3);
                config.set_key_value("filament_diameter", new ConfigOptionFloats{1.75, 1.75, 1.75});
                config.set_key_value("filament_colour", new ConfigOptionStrings{"#EE0000", "#00EE00", "#0000EE"});
                config.set_key_value("filament_map", new ConfigOptionInts{1, 1, 1});
                config.set_key_value("filament_volume_map", new ConfigOptionInts{0, 0, 0});
                config.set_key_value("flush_volumes_matrix", new ConfigOptionFloats{0., 200., 200., 200., 0., 200., 200., 200., 0.});
                config.set_key_value("filament_type", new ConfigOptionStrings{"PLA", "PLA", "Support"});
                config.set_key_value("filament_is_support", new ConfigOptionBools{false, false, true});
                config.set_deserialize_strict({{"support_filament", "0"}, {"support_interface_filament", "3"},
                                               {"support_top_z_distance", "0"}});
                SECTION("a dedicated interface is allowed at zero gap") {
                    REQUIRE(config.opt_bool("support_interface_not_for_body"));
                }
                SECTION("two painted colors can share a dedicated zero-gap interface") {
                    object->volumes.front()->mmu_segmentation_facets.set_triangle_from_string(0, "8");
                    REQUIRE(object->is_mm_painted());
                }
                SECTION("a virtual slot combines two colors") {
                    config.set_key_value("filament_type", new ConfigOptionStrings{"PLA", "PLA", "PLA"});
                    config.set_key_value("filament_is_support", new ConfigOptionBools{false, false, false});
                    config.set_key_value("filament_is_mixed", new ConfigOptionBools{false, false, true});
                    config.set_key_value("filament_mixed_components", new ConfigOptionStrings{"", "", "1,2"});
                    config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings{"", "", "0.5,0.5"});
                    config.set_deserialize_strict({{"support_filament", "1"}, {"support_interface_filament", "0"},
                                                   {"support_top_z_distance", "0.2"}, {"enable_mixed_color_sublayer", "1"}});
                    SECTION("a blended island uses the materials of its components") {
                        object->volumes[1]->config.set_key_value("extruder", new ConfigOptionInt(3));
                        change_material = true;
                    }
                    SECTION("a blend elsewhere leaves a solid-color island eligible") {
                        object->volumes.front()->config.set_key_value("extruder", new ConfigOptionInt(3));
                        object->volumes[1]->config.set_key_value("extruder", new ConfigOptionInt(1));
                    }
                    SECTION("a support-only component cannot form the model contact") {
                        object->volumes[1]->config.set_key_value("extruder", new ConfigOptionInt(3));
                        config.option<ConfigOptionBools>("filament_is_support")->get_at(1) = true;
                        expect_anchor = false;
                    }
                    SECTION("an explicitly selected support base must be a physical filament") {
                        config.set_deserialize_strict({{"support_filament", "3"}});
                        expect_anchor = false;
                    }
                }
                SECTION("the interface filament is also available to the base") {
                    config.set_deserialize_strict({{"support_interface_not_for_body", "0"}});
                    expect_anchor = false;
                }
            }
            SECTION("support-only PLA cannot stand in for ordinary PLA") {
                config.option<ConfigOptionBools>("filament_is_support")->get_at(0) = true;
                expect_anchor = false;
            }
            SECTION("a soluble base is excluded") {
                config.set_key_value("filament_soluble", new ConfigOptionBools{true, false});
                expect_anchor = false;
            }
        }
        SECTION("a PETG region away from a PLA tip disables the whole mixed object") {
            multicolor = true;
            object->volumes[0]->config.set_key_value("extruder", new ConfigOptionInt(2));
        }
        SECTION("a mixed object leaves automatic supports unchanged") {
            multicolor = true;
            object->volumes[1]->config.set_key_value("extruder", new ConfigOptionInt(2));
            config.set_deserialize_strict({{"support_filament", "0"}});
        }
        SECTION("a different fixed base material is excluded") {
            config.set_deserialize_strict({{"support_filament", "2"}});
        }
        SECTION("height-based filament changes are checked against the model material") {
            auto &custom = model.plates_custom_gcodes[model.curr_plate_index];
            custom.mode = CustomGCode::MultiAsSingle;
            custom.gcodes.push_back({5., CustomGCode::ToolChange, 2, "", ""});
            SECTION("a change to PETG is excluded") { expect_anchor = false; }
            SECTION("a change to another PLA color is allowed") {
                config.option<ConfigOptionStrings>("filament_type")->values[1] = "PLA";
                expect_anchor = true;
            }
        }
        SECTION("a second object using a different color can share the automatic base") {
            multicolor = expect_anchor = true;
            config.option<ConfigOptionStrings>("filament_type")->values[1] = "PLA";
            config.set_deserialize_strict({{"support_filament", "0"}});
            add_second_object();
        }
        SECTION("a fixed matching base is independent of another object's material") {
            multicolor = expect_anchor = true;
            add_second_object();
        }
        SECTION("adding a PETG object invalidates the previously automatic PLA base") {
            config.set_deserialize_strict({{"support_filament", "0"}});
            add_foreign_object = expect_anchor = true;
            SECTION("the second filament was unused") {
                REQUIRE(config.opt_int("support_interface_filament") == 0);
            }
            SECTION("the second filament was previously only a dedicated interface") {
                config.set_deserialize_strict({{"support_interface_filament", "2"}});
            }
        }
    }

    object->add_instance();
    if (tree)
        object->instances.front()->set_offset(Vec3d(80., 80., 0.));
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
    if (multicolor)
        REQUIRE(print.object_extruders().size() == 2);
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
            const auto &starts = layer->support_path_starts;
            CHECK((std::find(starts.begin(), starts.end(), ends[i]) != starts.end()) ==
                  (i == 0 || (i == 3 && !supported_end)));
        }
        REQUIRE(layer->support_island_anchors.empty());
        const auto starts = layer->support_path_starts;
        config.set_deserialize_strict({{"support_anchor_limit_speed", "0"}, {"support_anchor_limit_acceleration", "0"}});
        print.apply(model, config);
        CHECK(part.is_step_done(posSupportMaterial));
        CHECK(layer->support_path_starts == starts);
        config.set_deserialize_strict({{"support_anchor_small_islands", "0"}});
        print.apply(model, config);
        print.process();
        CHECK(layer->support_path_starts.empty());
        CHECK(layer->floating_islands.empty());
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
                    if (line.points.empty() || (point - point.projection_onto(line)).cast<double>().norm() > scale_(0.12))
                        continue;
                    REQUIRE(path->role() == erSupportMaterial);
                    const auto shell = union_ex(path->polygons_covered_by_width());
                    REQUIRE(std::any_of(shell.begin(), shell.end(), [&](const ExPolygon &p) { return p.contains(point); }));
                    if (dynamic_cast<const ExtrusionPath *>(path)) {
                        // The native sheath leaves its usual opening at the seam.
                        CHECK(line.first_point() != line.last_point());
                        const auto island = std::find_if(layer->lslices.begin(), layer->lslices.end(),
                                                         [&](const ExPolygon &p) { return p.contains(point); });
                        REQUIRE(island != layer->lslices.end());
                        // Follow the actual path across the hollow tip. There must be a gap
                        // outside the model before the far side of the same wall.
                        const Vec2d outward = (point.projection_onto(island->contour) - point).cast<double>();
                        REQUIRE(outward.norm() > 0.);
                        const double extent = get_extents(line).size().cast<double>().norm();
                        const Point far = point + (outward.normalized() * extent).cast<coord_t>();
                        const auto gaps = diff_pl(Polyline{point, far}, shell);
                        const auto hollow = std::find_if(gaps.begin(), gaps.end(), [&](const Polyline &gap) {
                            return gap.first_point() != far && gap.last_point() != far;
                        });
                        REQUIRE(hollow != gaps.end());
                        CHECK_FALSE(island->contains(Line(hollow->first_point(), hollow->last_point()).midpoint()));
                    }
                    const auto *lower = part.get_support_layer_at_printz(support->bottom_z(), EPSILON);
                    REQUIRE(lower != nullptr);
                    const auto below = lower->support_fills.flatten();
                    Polygons branches;
                    for (const auto *other : below.entities)
                        if (other->role() == erSupportMaterial)
                            other->polygons_covered_by_width(branches, 0.f);
                    CHECK(!intersection(shell, union_ex(branches)).empty());
                    found = true;
                }
                REQUIRE(found);
                if (check_tree_gap) {
                    // The other overhang starts at the same Z. Its regular
                    // support must end two layers below the direct tip.
                    const Point other = get_extents(layer->lslices).max + Point::new_scale(-3., -3.);
                    const Polygons middle{Polygon{other + Point::new_scale(-1., -1.), other + Point::new_scale(1., -1.),
                                                   other + Point::new_scale(1., 1.), other + Point::new_scale(-1., 1.)}};
                    double top = 0.;
                    for (const auto *sl : part.support_layers()) {
                        if (sl->print_z > z + EPSILON)
                            break;
                        if (!intersection(middle, sl->support_fills.polygons_covered_by_width()).empty())
                            top = sl->print_z;
                    }
                    CHECK(top == Approx(z - 0.4).margin(EPSILON));
                }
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
    if (change_material || add_foreign_object) {
        if (change_material)
            config.option<ConfigOptionStrings>("filament_type")->values[1] = "PETG";
        else
            add_second_object();
        print.apply(model, config);
        print.process();
        for (const Layer *layer : print.objects().front()->layers())
            REQUIRE(layer->support_island_anchors.empty());
        if (change_material) {
            config.option<ConfigOptionStrings>("filament_type")->values[1] = "PLA";
            print.apply(model, config);
            print.process();
            const auto &layers = print.objects().front()->layers();
            REQUIRE(std::any_of(layers.begin(), layers.end(), [](const Layer *l) { return !l->support_island_anchors.empty(); }));
        }
    }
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
    float post_size = 1.f;
    SECTION("normal support") {}
    SECTION("a tree can reach the wall without a regular overhang") {
        post_size = 3.6f;
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_slim"},
                                       {"support_threshold_angle", "5"}});
        SECTION("a dedicated interface") {}
        SECTION("a dense same-material interface without a roof here") {
            config.set_deserialize_strict({{"support_interface_filament", "1"}});
        }
    }
    SECTION("a hollow tree tip can reach an inset first wall") {
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_slim"}, {"wall_loops", "3"},
                                       {"wall_generator", "classic"}, {"inner_wall_line_width", "0.42"},
                                       {"outer_wall_line_width", "0.42"}, {"support_line_width", "0.42"}});
    }
    Model model;
    ModelObject *object = model.add_object();
    auto post = make_cube(post_size, post_size, 6.);
    post.translate(3.f - 0.5f * post_size, 3.f - 0.5f * post_size, 0.f);
    object->add_volume(std::move(post));
    auto top = make_cube(6., 6., 2.);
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
    const Layer &layer = *part.get_layer(30);
    REQUIRE(layer.lslices.size() == 1);
    REQUIRE(layer.lslices.front().overlaps(layer.lower_layer->lslices.front()));
    REQUIRE_FALSE(layer.support_island_anchors.empty());
    const Point start = layer.support_island_anchors.front();
    const auto *support = part.get_support_layer_at_printz(layer.bottom_z(), EPSILON);
    REQUIRE(support != nullptr);
    Polygons tips;
    const auto flat = support->support_fills.flatten();
    const auto role = is_tree(part.config().support_type) ? erSupportMaterial : erSupportTransition;
    for (const auto *path : flat.entities)
        if (path->role() == role)
            path->polygons_covered_by_width(tips, 0.f);
    CHECK(Geometry::contains(union_ex(tips), start));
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
    object->add_volume(make_cube(extension ? 8. : 1., extension ? 4. : 1., 0.8));
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();

    PrintObject &part = *print.get_object(0);
    REQUIRE(part.layer_count() == 4);
    Layer &lower = *part.get_layer(2);
    REQUIRE(lower.lslices.size() == 1);
    const Point center = get_extents(lower.lslices.front()).center();
    auto point = [&](double x, double y) -> Point { return center + Point::new_scale(x, y); };
    ExtrusionPath path(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    path.polyline.points = {point(-0.1, 0.), point(0.1, 0.)};
    for (Layer *layer : {&lower, lower.lower_layer}) {
        auto *region = layer->get_region(0);
        region->perimeters.clear();
        region->thin_fills.clear();
        region->fills.clear();
        region->perimeters.append(path);
    }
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
        CHECK_FALSE(Geometry::contains(anchors.slices(*lower.lower_layer), point(3., 0.)));
        CHECK(Geometry::contains(anchors.slices(*part.get_layer(0)), point(3., 0.)));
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

TEST_CASE("A small outer loop can start on the edge of a lower bead inside a larger slice", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    config.set_deserialize_strict({{"enable_support", "1"}, {"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                   {"support_anchor_small_islands", "0"}, {"support_on_build_plate_only", "1"},
                                   {"sparse_infill_density", "0%"}, {"top_shell_layers", "0"}, {"bottom_shell_layers", "0"},
                                   {"layer_height", "0.2"}, {"initial_layer_print_height", "0.2"}});
    bool partial = true;
    double separation = 0.38;
    bool short_loop = false;
    bool tied = false;
    SECTION("equally deep contacts start along the lower line") {
        tied = true;
        config.set_deserialize_strict({{"seam_gap", "0%"}});
    }
    SECTION("a lower loop consumed by seam clipping cannot carry the start") {
        short_loop = true;
        config.set_deserialize_strict({{"seam_gap", "15%"}});
    }
    SECTION("the lower line catches only the far vertex") {}
    SECTION("normal support uses the same start") { config.set_deserialize_strict({{"support_type", "normal(auto)"}}); }
    SECTION("the entire loop already rests on the model") { separation = 0.; partial = false; }
    SECTION("no real contact means no seam override") { separation = 0.60; partial = false; }

    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(6., 6., 2.));
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    REQUIRE_NOTHROW(print.process());
    Layer *upper = print.get_object(0)->layers().back();
    Layer *lower = upper->lower_layer;
    for (Layer *layer : {lower, upper}) {
        auto *region = layer->get_region(0);
        region->perimeters.clear();
        region->fills.clear();
        region->thin_fills.clear();
    }
    const auto center = get_extents(upper->lslices).center();
    auto pt = [&](double x, double y) -> Point { return center + Point::new_scale(x, y); };
    ExtrusionPath base(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    base.polyline.points = {pt(-1., -separation), pt(1., -separation)};
    ExtrusionEntityCollection bottom;
    bottom.append(base);
    if (short_loop) {
        ExtrusionPath speck = base;
        speck.polyline.points = {pt(0., 0.18), pt(-0.009, 0.17), pt(0.009, 0.17), pt(0., 0.18)};
        bottom.append(ExtrusionLoop(speck));
    }
    lower->get_region(0)->perimeters.append(bottom);
    ExtrusionPath tip(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    tip.polyline.points = {pt(0., 0.18), pt(-0.09, 0.08), pt(0., 0.), pt(0.09, 0.08), pt(0., 0.18)};
    if (tied)
        tip.polyline.points = {pt(0., 0.14), pt(0., 0.), pt(0.14, 0.), pt(0.14, 0.14), pt(0., 0.14)};
    ExtrusionEntityCollection top;
    top.append(ExtrusionLoop(tip));
    upper->get_region(0)->perimeters.append(top);
    REQUIRE(upper->support_island_anchors.empty());
    config.set_deserialize_strict({{"support_anchor_small_islands", "1"}});
    print.apply(model, config);
    REQUIRE_NOTHROW(print.process());
    REQUIRE(upper->support_island_anchors.size() == size_t(partial));
    if (partial)
        REQUIRE(upper->support_island_anchors.front() == pt(0., 0.));
    if (short_loop) {
        config.set_deserialize_strict({{"seam_gap", "0%"}});
        print.apply(model, config);
        print.process();
        REQUIRE(upper->support_island_anchors.empty());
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

TEST_CASE("A loop consumed by the seam gap cannot block the next island", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                    {"support_anchor_small_islands", "0"}, {"seam_gap", "15%"}});
    bool printed = false;
    bool open = false;
    bool mixed = false;
    SECTION("a clipped loop allows a tree to reach the first printed wall") {}
    SECTION("a real line in the same island preserves the obstacle") { printed = mixed = true; }
    SECTION("a scarf seam may keep a very short loop") {
        config.set_deserialize_strict({{"override_filament_scarf_seam_setting", "1"}, {"seam_slope_type", "external"}});
        printed = true;
    }
    SECTION("a normal support also sees the first printed wall") {
        config.set_deserialize_strict({{"support_type", "normal(auto)"}, {"support_style", "default"}});
    }
    SECTION("a zero gap preserves the original obstacle") {
        config.set_deserialize_strict({{"seam_gap", "0%"}});
        printed = true;
    }
    SECTION("a short open extrusion remains an obstacle") { printed = open = true; }

    Model model;
    ModelObject *object = model.add_object();
    auto box = [&](double x, double z, double size, double height) {
        auto mesh = make_cube(size, size, height);
        mesh.translate(float(x), 0.f, float(z));
        object->add_volume(std::move(mesh));
    };
    box(0., 0., 5., 5.);
    box(10., 4., 1.6, 1.);
    box(10.5, 3.8, 0.6, 0.2);
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    PrintObject &part = *print.get_object(0);
    Layer *lower = part.get_layer(19);
    Layer *upper = lower->upper_layer;
    REQUIRE(lower->print_z == Approx(4.));
    const auto &islands = lower->lslices;
    REQUIRE(islands.size() == 2);
    const auto &tiny = islands[islands.front().area() < islands.back().area() ? 0 : 1];
    const Point center = get_extents(tiny).center();
    auto pt = [&](double x, double y) -> Point { return center + Point::new_scale(x, y); };
    auto *region = lower->get_region(0);
    region->perimeters.clear();
    region->fills.clear();
    region->thin_fills.clear();
    ExtrusionPath path(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    path.polyline.points = {pt(0., 0.), pt(0.015, 0.), pt(0., 0.015)};
    ExtrusionEntityCollection group;
    if (open)
        group.append(path);
    else {
        path.polyline.points.push_back(pt(0., 0.));
        group.append(ExtrusionLoop(path));
        if (mixed) {
            path.polyline.points = {pt(-0.08, 0.), pt(0.08, 0.)};
            group.append(path);
        }
    }
    region->perimeters.append(group);

    config.set_deserialize_strict({{"support_anchor_small_islands", "1"}});
    print.apply(model, config);
    print.process();
    IslandAnchors anchors;
    SupportParameters params(part);
    anchors.prepare(part, params);
    const auto &obstacles = anchors.slices(*lower);
    CHECK(std::any_of(obstacles.begin(), obstacles.end(), [&](const ExPolygon &poly) { return poly.contains(center); }) == printed);
    CHECK(tiny.contains(center));
    REQUIRE(upper->floating_islands.size() == upper->lslices.size());
    for (size_t i = 0; i < upper->lslices.size(); ++i)
        CHECK(upper->floating_islands[i] == (!printed && upper->lslices[i].contains(center)));
    IslandAnchorLayer sites;
    anchors.collect(*upper, params, {}, {}, sites);
    const bool has_seam = std::any_of(sites.walls.begin(), sites.walls.end(), [](const IslandAnchorWall &wall) { return !wall.seams.empty(); });
    CHECK(has_seam == !printed);
    if (!printed && is_tree(part.config().support_type)) {
        REQUIRE_FALSE(upper->support_island_anchors.empty());
        const auto *support = part.get_support_layer_at_printz(lower->print_z, EPSILON);
        REQUIRE(support != nullptr);
        const auto base = union_ex(support->support_fills.polygons_covered_by_width());
        const Point seam = upper->support_island_anchors.front();
        REQUIRE(std::any_of(base.begin(), base.end(), [&](const ExPolygon &poly) { return poly.contains(seam); }));
    }
}

TEST_CASE("A hybrid tree can anchor a second-layer wall on the build plate", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                   {"support_interface_filament", "1"}, {"support_top_z_distance", "0.22"},
                                   {"support_interface_spacing", "0.5"}});
    SECTION("with a support brim") { config.set_deserialize_strict({{"raft_first_layer_expansion", "5"}}); }
    SECTION("without a support brim") { config.set_deserialize_strict({{"raft_first_layer_expansion", "0"}}); }
    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(6., 6., 5.));
    TriangleMesh island = make_cube(4., 4., 4.8);
    island.translate(12.f, 0.f, 0.2f);
    object->add_volume(std::move(island));
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    const PrintObject &part = *print.get_object(0);
    const Layer *layer = part.get_layer(1);
    REQUIRE(layer->support_island_anchors.size() == 1);
    const SupportLayer *support = part.get_support_layer_at_printz(layer->bottom_z(), EPSILON);
    REQUIRE(support != nullptr);
    REQUIRE(support->bottom_z() == Approx(0.).margin(EPSILON));
    const auto base = union_ex(support->support_fills.polygons_covered_by_width());
    const Point &seam = layer->support_island_anchors.front();
    REQUIRE(std::any_of(base.begin(), base.end(), [&](const ExPolygon &area) { return area.contains(seam); }));
}

TEST_CASE("A neighboring branch leaves the contact wall under a narrow start", "[SupportIslandAnchor]")
{
    auto config = anchor_config();
    config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_interface_filament", "1"},
                                   {"support_line_width", "0.42"}, {"tree_support_tip_diameter", "1.5"},
                                   {"wall_generator", "classic"}, {"wall_loops", "1"}, {"outer_wall_line_width", "0.45"}});
    Model model;
    auto *object = model.add_object();
    auto box = [object](float x, float y, float z, float width, float height) {
        auto mesh = make_cube(width, width, height);
        mesh.translate(x, y, z);
        object->add_volume(std::move(mesh));
    };
    box(0.f, 0.f, 0.f, 4.f, 8.f);
    float stem_height = 0.6f;
    SECTION("An organic tip crosses the top gap") {
        config.set_deserialize_strict({{"support_style", "tree_organic"}, {"support_top_z_distance", "0.2"},
                                       {"support_interface_top_layers", "3"}, {"support_interface_spacing", "0.5"}});
        box(11.5f, -0.5f, 6.6f, 5.f, 2.f);
    }
    SECTION("A bare hybrid tip retains its opening at zero gap") {
        config.set_deserialize_strict({{"support_style", "tree_hybrid"}, {"support_top_z_distance", "0"},
                                       {"support_interface_top_layers", "0"}});
        box(12.5f, 0.5f, 6.6f, 3.f, 2.f);
    }
    SECTION("A hybrid tip keeps its wall where a thicker branch passes under the start") {
        config.set_deserialize_strict({{"support_style", "tree_hybrid"}, {"support_interface_filament", "2"},
                                       {"support_on_build_plate_only", "0"}, {"support_interface_top_layers", "3"},
                                       {"tree_support_tip_diameter", "0.8"}, {"tree_support_branch_diameter", "2"},
                                       {"independent_support_layer_height", "0"}});
        stem_height = 1.f;
        box(13.f, 1.f, 7.f, 2.f, 2.f);
    }
    box(13.75f, 1.75f, 6.f, 0.5f, stem_height);
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();

    const auto &part = *print.get_object(0);
    const auto *support = part.get_support_layer_at_printz(6., EPSILON);
    REQUIRE(support != nullptr);
    Polygons tips;
    const auto paths = support->support_fills.flatten();
    for (const auto *path : paths.entities)
        if (path->role() == erSupportMaterial)
            path->polygons_covered_by_width(tips, 0.f);
    const auto walls = part.get_layer(30)->get_region(0)->perimeters.flatten();
    REQUIRE(walls.entities.size() == 2);
    const auto *wall = walls.entities[0]->length() < walls.entities[1]->length() ? walls.entities[0] : walls.entities[1];
    const auto line = wall->as_polyline();
    REQUIRE_FALSE(line.points.empty());
    CHECK(diff_pl(Polylines{line}, union_(tips)).empty());
}

TEST_CASE("A hybrid branch keeps its opening through every interface layer", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                   {"support_interface_top_layers", "3"}, {"independent_support_layer_height", "0"},
                                   {"support_remove_small_overhang", "0"}});
    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(6., 6., 9.));
    // The first wall starts one layer below a wider overhang. Its branch
    // passes through the surrounding overhang's dense interface.
    TriangleMesh step = make_cube(2., 2., 0.2);
    step.translate(12.f, 0.f, 6.f);
    object->add_volume(std::move(step));
    TriangleMesh top = make_cube(10., 10., 3.);
    top.translate(8.f, -4.f, 6.2f);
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
    for (double z : {6., 5.8, 5.6}) {
        CAPTURE(z);
        const SupportLayer *support = part.get_support_layer_at_printz(z, EPSILON);
        REQUIRE(support != nullptr);
        Polylines branches;
        Polygons roof;
        const auto paths = support->support_fills.flatten();
        for (const auto *path : paths.entities) {
            if (path->role() == erSupportMaterial)
                path->collect_polylines(branches);
            else if (path->role() == erSupportMaterialInterface)
                path->polygons_covered_by_width(roof, 0.f);
        }
        REQUIRE_FALSE(branches.empty());
        REQUIRE_FALSE(roof.empty());
        CHECK(intersection_pl(branches, union_ex(roof)).empty());
    }
}

TEST_CASE("A tree reaches an open start from an unobstructed direction", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"},
                                   {"support_anchor_small_islands", "0"}, {"support_line_width", "0.42"},
                                   {"tree_support_tip_diameter", "0.8"}, {"support_top_z_distance", "0.2"},
                                   {"support_interface_top_layers", "0"}, {"support_interface_filament", "1"}});
    bool blocked = false;
    bool side_wall = false;
    bool thin_wall = false;
    bool separate_cells = false;
    config.set_deserialize_strict({{"support_object_xy_distance", "0.35"}});
    SECTION("an organic tip also uses the opening") {
        config.set_deserialize_strict({{"support_style", "tree_organic"}});
    }
    SECTION("an adjacent model leaves a narrow opening after XY clearance") {
        side_wall = true;
    }
    SECTION("the entire sector is inside the adjacent model clearance") {
        side_wall = blocked = true;
    }
    SECTION("only the far side of a thin wall has room for the branch") {
        side_wall = thin_wall = true;
        config.set_deserialize_strict({{"tree_support_tip_diameter", "1.6"}});
        SECTION("the contacts fall in separate sampling cells") {
            config.set_deserialize_strict({{"tree_support_branch_diameter", "2"}});
            separate_cells = true;
        }
        SECTION("both ends share a sampling cell") {}
    }
    SECTION("the only opening lies between the usual directions") {}
    SECTION("a blocker across the opening is respected") { blocked = true; }

    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(6., 6., 6.2));
    auto wall = make_cube(thin_wall ? 0.42 : 6., 6., 0.2);
    wall.translate(14.f, 0.f, 6.f);
    object->add_volume(std::move(wall));
    auto mask = make_cube((blocked ? 1.6 : 1.29) - (side_wall ? 0.35 : 0.), 6., 6.2);
    mask.translate(12.f, 0.f, 0.f);
    object->add_volume(std::move(mask), side_wall ? ModelVolumeType::MODEL_PART : ModelVolumeType::SUPPORT_BLOCKER);
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    PrintObject &part = *print.get_object(0);
    Layer *layer = part.layers().back();
    const Point start = get_extents(layer->lslices).max +
                        (thin_wall ? Point::new_scale(-0.22, -4.5) : Point::new_scale(-5.75, -3.));
    ExtrusionPath path(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    const Point end = start + (thin_wall ? Point::new_scale(0., 3.) : Point::new_scale(3., 0.));
    path.polyline.points = {start, end};
    ExtrusionEntityCollection group;
    group.append(path);
    auto *region = layer->get_region(0);
    region->perimeters.clear();
    region->perimeters.append(group);
    region->fills.clear();
    region->thin_fills.clear();

    config.set_deserialize_strict({{"support_anchor_small_islands", "1"}});
    print.apply(model, config);
    print.process();
    const auto *support = part.get_support_layer_at_printz(layer->bottom_z(), EPSILON);
    if (!support) {
        REQUIRE(blocked);
        return;
    }
    const auto &starts = layer->support_path_starts;
    CHECK((std::find(starts.begin(), starts.end(), start) != starts.end()) == !blocked);
    const auto tips = union_ex(support->support_fills.polygons_covered_by_width());
    if (separate_cells)
        CHECK(Geometry::contains(tips, end));
    auto hit = std::find_if(tips.begin(), tips.end(), [&](const ExPolygon &tip) { return tip.contains(start); });
    REQUIRE((hit != tips.end()) == !blocked);
    if (!blocked) {
        if (side_wall)
            CHECK(intersection_ex(*hit, offset(layer->lower_layer->lslices, scale_(0.35))).empty());
        else {
            const auto masks = part.slice_support_blockers();
            CHECK(intersection_ex(*hit, masks.at(layer->id())).empty());
        }
        const auto *below = part.get_support_layer_at_printz(support->bottom_z(), EPSILON);
        REQUIRE(below != nullptr);
        CHECK_FALSE(intersection_ex(*hit, below->support_fills.polygons_covered_by_width()).empty());
    }
}

TEST_CASE("New islands share one first layer across all their regions", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config = anchor_config();
    SECTION("normal supports") {}
    SECTION("organic tree supports") {
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_organic"}});
    }
    SECTION("hybrid tree supports") {
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_hybrid"}});
    }
    Model model;
    auto *object = model.add_object();
    auto box = [object](float x, float z, float size, float height) {
        auto mesh = make_cube(size, size, height);
        mesh.translate(x, 0.f, z);
        object->add_volume(std::move(mesh));
    };
    box(0., 0., 8., 5.);
    box(14., 3., 10., 2.);
    box(30., 3., 1.6, 2.);
    box(0., 5., 32., 1.);
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    object->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.set_status_silent();
    print.set_no_check_flag(true);
    print.process();
    const auto &part = *print.get_object(0);
    for (const Layer *layer : part.layers()) {
        CAPTURE(layer->print_z);
        if (!layer->lower_layer) {
            CHECK(layer->floating_islands.empty());
            continue;
        }
        REQUIRE(layer->floating_islands.size() == layer->lslices.size());
        const bool starts = layer->bottom_z() == Approx(3.);
        if (starts) {
            REQUIRE(layer->lslices.size() == 3);
            for (const ExPolygon &island : layer->lslices)
                if (get_extents(island).min.x() != get_extents(layer->lslices).min.x())
                    CHECK(std::any_of(layer->support_island_anchors.begin(), layer->support_island_anchors.end(),
                                      [&](const Point &p) { return island.contains(p); }));
        }
        const auto left = get_extents(layer->lslices).min.x();
        for (size_t i = 0; i < layer->lslices.size(); ++i)
            CHECK(layer->floating_islands[i] == (starts && get_extents(layer->lslices[i]).min.x() != left));
    }
}

TEST_CASE("Island motion follows the model footprint rather than path width", "[SupportIslandAnchor]")
{
    const Point origin(0, 0);
    ExtrusionPath first(erOverhangPerimeter, 0.08, 0.4f, 0.2f);
    first.polyline.points = {origin, Point::new_scale(0.4, 0.)};
    ExtrusionPath next(erExternalPerimeter, 0.08, 0.42f, 0.2f);
    next.polyline.points = {first.last_point(), Point::new_scale(10., 0.)};
    const ExPolygons lower{ExPolygon(BoundingBox(Point::new_scale(4., -1.), Point::new_scale(6., 1.)).polygon())};
    SECTION("new islands include unpinned walls and every infill line") {
        for (const auto role : {erExternalPerimeter, erPerimeter, erBridgeInfill, erInternalInfill, erSolidInfill}) {
            ExtrusionPath path(role, 0.08, 0.6f, 0.2f);
            path.polyline.points = {origin, Point::new_scale(40., 0.)};
            AnchoredStart island(true, false, &lower);
            CHECK(std::isinf(island.take(path.first_point(), path.last_point())));
            CHECK(std::isinf(island.take(next.first_point(), next.last_point())));
        }
    }
    SECTION("only the supported approach of an existing island is limited") {
        AnchoredStart regular(false, false, &lower);
        CHECK(regular.take(first.first_point(), first.last_point()) == 0.);
        AnchoredStart start(false, true, &lower);
        CHECK(std::isinf(start.take(first.first_point(), first.last_point())));
        CHECK(start.take(next.first_point(), next.last_point()) == Approx(3.6));
        CHECK(start.take(first.first_point(), first.last_point()) == 0.);
        std::reverse(next.polyline.points.begin(), next.polyline.points.end());
        CHECK(AnchoredStart(false, true, &lower).take(next.first_point(), next.last_point()) == Approx(4.));
    }
    SECTION("a hole and a thin section stop at the first boundary in either direction") {
        ExPolygon rim(BoundingBox(Point::new_scale(-2., -2.), Point::new_scale(2., 2.)).polygon());
        rim.holes.push_back(BoundingBox(Point::new_scale(-1.9, -1.), Point::new_scale(1.9, 1.)).polygon());
        const ExPolygons material{rim};
        const Point end = Point::new_scale(3., 0.);
        CHECK(AnchoredStart(false, true, &material).take(origin, end) == Approx(1.9));
        CHECK(AnchoredStart(false, true, &material).take(Point::new_scale(1.95, 0.), end) == Approx(0.05));
    }
    SECTION("a disabled limit or an existing lower limit is respected") {
        CHECK(AnchoredStart::limit(60., 20.) == 20.);
        CHECK(AnchoredStart::limit(10., 20.) == 10.);
        CHECK(AnchoredStart::limit(4000., 500.) == 500.);
        CHECK(AnchoredStart::limit(300., 500.) == 300.);
        CHECK(AnchoredStart::limit(4000., 0.) == 4000.);
        CHECK(AnchoredStart::limit(0., 500.) == 0.);
    }
    SECTION("a change of speed splits lines and arcs on the original path") {
        const Point a = Point::new_scale(1., 0.);
        CHECK(AnchoredStart::split_point(origin, a, 1., 0.25, nullptr) == Point::new_scale(0.25, 0.));
        for (const int sign : {-1, 1}) {
            const Point b = Point::new_scale(0., sign);
            ArcSegment arc(origin, scale_(1.), a, b, sign > 0 ? ArcDirection::Arc_Dir_CCW : ArcDirection::Arc_Dir_CW);
            const ExPolygons band{ExPolygon(BoundingBox(Point::new_scale(-1., -2.), Point::new_scale(0.5, 2.)).polygon())};
            AnchoredStart start(false, true, &band);
            CHECK(start.take(a, b, &arc) == Approx(PI / 3.).margin(1e-5));
            CHECK_FALSE(start.active());
            const Point cut = AnchoredStart::split_point(a, b, PI / 2., PI / 4., &arc);
            CHECK(std::abs(cut.x() - scale_(std::sqrt(0.5))) < 2.);
            CHECK(std::abs(cut.y() - sign * scale_(std::sqrt(0.5))) < 2.);
        }
    }
}

TEST_CASE("Cached support contacts reproduce model starts and motion", "[SupportIslandAnchor]")
{
    namespace fs = boost::filesystem;
    struct TempDirectory {
        fs::path path = fs::temp_directory_path() / fs::unique_path();
        ~TempDirectory() { boost::system::error_code ec; fs::remove_all(path, ec); }
    } dir;
    REQUIRE(fs::create_directory(dir.path));

    DynamicPrintConfig config;
    config.apply(anchor_config());
    config.set_deserialize_strict({{"support_interface_filament", "1"}, {"support_top_z_distance", "0.2"},
                                   {"initial_layer_speed", "5"}, {"initial_layer_acceleration", "500"},
                                   {"enable_prime_tower", "0"}});
    Model model;
    auto *object = model.add_object();
    object->add_volume(make_cube(8., 8., 5.));
    auto upper = make_cube(8., 8., 2.);
    upper.translate(14.f, 0.f, 3.f);
    object->add_volume(std::move(upper));
    object->add_instance()->set_offset(Vec3d(80., 80., 0.));
    auto prepare = [&](Print &print) {
        print.auto_assign_extruders(object);
        print.apply(model, config);
        print.set_status_silent();
        print.set_no_check_flag(true);
    };

    Print fresh;
    prepare(fresh);
    fresh.process();

    // Thin walls can start outside the slice. Both walls then share the
    // unassigned print group, but only the one on the new island is limited.
    Layer *first = fresh.get_object(0)->get_layer_at_printz(3.2, EPSILON);
    REQUIRE(first != nullptr);
    REQUIRE(first->lslices.size() == 2);
    for (const ExPolygon &slice : first->lslices) {
        const BoundingBox box = get_extents(slice);
        const Point edge(box.min.x(), box.center().y());
        ExtrusionPath wall(erExternalPerimeter, 0.06, 0.32f, 0.2f);
        wall.polyline.points = {edge - Point::new_scale(0.02, 0.), edge + Point::new_scale(1., 0.)};
        ExtrusionEntityCollection group;
        group.append(wall);
        first->get_region(0)->perimeters.append(group);
    }
    int count = 0;
    REQUIRE(fresh.export_cached_data(dir.path.string(), count) == 0);
    REQUIRE(count == 1);

    Print cached;
    prepare(cached);
    REQUIRE(cached.load_cached_data(dir.path.string()) == 0);
    const auto &layers = fresh.get_object(0)->layers();
    const auto &restored = cached.get_object(0)->layers();
    REQUIRE(restored.size() == layers.size());
    size_t seams = 0;
    for (size_t i = 0; i < layers.size(); ++i) {
        CHECK(restored[i]->support_island_anchors == layers[i]->support_island_anchors);
        CHECK(restored[i]->support_path_starts == layers[i]->support_path_starts);
        CHECK(restored[i]->floating_islands == layers[i]->floating_islands);
        seams += restored[i]->support_island_anchors.size();
    }
    REQUIRE(seams > 0);
    cached.process(nullptr, true);
    auto motions = [&](Print &print, const char *file) {
        const auto path = (dir.path / file).string();
        GCodeProcessorResult result;
        print.export_gcode(path, &result, nullptr);
        // The two boxes have equal sections. Only the right one starts at Z=3.2.
        bool wall = false, fill = false, neighbor = false, next_layer = false;
        for (const auto &move : result.moves) {
            if (move.type != EMoveType::Extrude || !(is_perimeter(move.extrusion_role) || is_infill(move.extrusion_role)))
                continue;
            const bool right = move.position.x() > 91.f;
            if (std::abs(move.position.z() - 3.2f) < EPSILON) {
                if (right) {
                    CHECK(move.feedrate <= 5.f + EPSILON);
                    wall |= is_perimeter(move.extrusion_role);
                    fill |= is_infill(move.extrusion_role);
                } else if (is_perimeter(move.extrusion_role)) {
                    CHECK(move.feedrate > 5.f);
                    neighbor = true;
                }
            } else if (right && std::abs(move.position.z() - 3.4f) < EPSILON)
                next_layer |= move.feedrate > 5.f;
        }
        CHECK(wall);
        CHECK(fill);
        CHECK(neighbor);
        CHECK(next_layer);
        std::ifstream input(path);
        std::vector<std::string> commands;
        for (std::string line; std::getline(input, line);)
            if (line.rfind("G1 ", 0) == 0 || line.rfind("G2 ", 0) == 0 ||
                line.rfind("G3 ", 0) == 0 || line.rfind("M204 ", 0) == 0)
                commands.push_back(line);
        return commands;
    };
    const auto expected = motions(fresh, "fresh.gcode");
    REQUIRE(!expected.empty());
    CHECK((expected == motions(cached, "cached.gcode")));

    config.set_deserialize_strict({{"support_anchor_small_islands", "0"}});
    Print disabled;
    prepare(disabled);
    REQUIRE(disabled.load_cached_data(dir.path.string()) == 0);
    CHECK(disabled.get_object(0)->layers().empty());
}

TEST_CASE("Supports starting on a model keep their paths and contact through the interface", "[SupportIslandAnchor]")
{
    DynamicPrintConfig config;
    config.apply(anchor_config());
    config.set_deserialize_strict({{"support_on_build_plate_only", "0"}, {"support_interface_bottom_layers", "2"},
        {"support_top_z_distance", "0.2"}, {"support_bottom_z_distance", "0"}, {"independent_support_layer_height", "0"},
        {"initial_layer_speed", "5"}, {"initial_layer_acceleration", "500"}, {"enable_prime_tower", "0"}});
    Model model;
    auto *object = model.add_object();
    object->add_volume(make_cube(28., 28., 2.));
    auto upper = make_cube(8., 6., 1.);
    upper.translate(10.f, 11.f, 6.f);
    object->add_volume(std::move(upper));
    object->add_instance()->set_offset(Vec3d(85., 85., 0.));
    auto slice = [&](Print &print) {
        print.auto_assign_extruders(object);
        print.apply(model, config);
        print.set_status_silent();
        print.set_no_check_flag(true);
        print.process();
    };
    SECTION("only the first interface and the first support above it use first layer limits") {
        Print print;
        slice(print);
        const PrintObject &part = *print.get_object(0);
        ExPolygons contact;
        for (double z : {2.2, 2.4, 2.6, 2.8}) {
            CAPTURE(z);
            const SupportLayer *layer = part.get_support_layer_at_printz(z, EPSILON);
            REQUIRE(layer);
            Polygons base, boundary;
            for (const auto *entity : layer->support_fills.entities)
                entity->polygons_covered_by_width(entity->role() == erSupportMaterialInterface ? boundary : base, 0.f);
            CHECK(layer->support_path_starts.empty() == (z == 2.4 || z == 2.8));
            if (z <= 2.4)
                CHECK_FALSE(boundary.empty());
            if (z <= 2.6) {
                contact = z == 2.2 ? union_ex(base) : intersection_ex(contact, base);
                CHECK_FALSE(contact.empty());
            }
        }
        namespace fs = boost::filesystem;
        const fs::path file = fs::temp_directory_path() / fs::unique_path("%%%%-%%%%.gcode");
        GCodeProcessorResult result;
        print.export_gcode(file.string(), &result, nullptr);
        fs::remove(file);
        std::set<int> limited, regular;
        for (const auto &move : result.moves) {
            if (move.type != EMoveType::Extrude || !is_support(move.extrusion_role))
                continue;
            const int z = int(std::round(10. * move.position.z()));
            if (z >= 22 && z <= 28)
                (move.feedrate <= 5.f + EPSILON ? limited : regular).insert(z);
        }
        CHECK((limited == std::set<int>{22, 26}));
        CHECK((regular == std::set<int>{24, 28}));
    }
    SECTION("the contact follows the tree root even on a different Z grid") {
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_slim"},
            {"support_bottom_z_distance", "0.2"}, {"support_interface_filament", "1"}});
        SECTION("synchronized") {
            config.set_deserialize_strict({{"independent_support_layer_height", "0"}});
        }
        SECTION("independent") {
            config.set_deserialize_strict({{"independent_support_layer_height", "1"}});
        }
        Print print;
        slice(print);
        ConstSupportLayerPtrs printed;
        for (const SupportLayer *layer : print.get_object(0)->support_layers())
            if (!layer->support_fills.empty())
                printed.push_back(layer);
        REQUIRE(printed.size() >= 3);
        const SupportLayer &tip = *printed[0];
        const SupportLayer &root = *printed[1];
        CHECK(tip.bottom_z() == Approx(2.));
        CHECK(tip.print_z == Approx(root.bottom_z()));
        CHECK_FALSE(tip.support_path_starts.empty());
        CHECK_FALSE(root.support_path_starts.empty());
        CHECK(printed[2]->support_path_starts.empty());

        Polylines patch;
        tip.support_fills.collect_polylines(patch);
        REQUIRE_FALSE(patch.empty());
        for (const auto *entity : tip.support_fills.entities) {
            const auto *path = dynamic_cast<const ExtrusionPath *>(entity);
            REQUIRE(path);
            CHECK(tip.print_z - path->height == Approx(2.));
        }
        const auto footprint = root.support_fills.polygons_covered_by_width();
        CHECK(diff_pl(patch, footprint).empty());
        CHECK_FALSE(diff(footprint, tip.support_fills.polygons_covered_by_width()).empty());
    }
    SECTION("an existing contact only needs motion limits on the root") {
        config.set_deserialize_strict({{"support_type", "tree(auto)"}, {"support_style", "tree_slim"},
            {"independent_support_layer_height", "1"}, {"support_interface_filament", "1"}});
        Print print;
        slice(print);
        size_t starts = 0;
        for (const SupportLayer *layer : print.get_object(0)->support_layers()) {
            if (layer->support_fills.empty())
                continue;
            if (starts == 0) {
                CHECK(layer->bottom_z() <= 2. + EPSILON);
                CHECK_FALSE(layer->support_path_starts.empty());
            } else
                CHECK(layer->support_path_starts.empty());
            ++starts;
        }
        CHECK(starts > 1);
    }
}
