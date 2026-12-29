#ifndef slic3r_SupportAnchors_hpp_
#define slic3r_SupportAnchors_hpp_

#include <functional>
#include <optional>
#include "../ExPolygon.hpp"

namespace Slic3r {
class Layer;
class PrintObject;
struct SupportParameters;

struct IslandAnchorWall {
    struct Candidate { Point seam, center; };
    // A loop has one movable seam. Open ends and turns each need their own support.
    std::vector<Candidate> seams;
    std::vector<Candidate> points;
    bool closed = false;
};

struct IslandAnchorLayer {
    std::vector<IslandAnchorWall> walls;
    Polygons keep_out;

    void reuse_contacts(Layer &layer, const Polygons &paths);
    void install(Layer &layer, const std::function<bool(const IslandAnchorWall::Candidate &)> &place) const;
};

using IslandAnchorLayers = std::vector<IslandAnchorLayer>;

// A support-only view of the model and its extrusion paths. Both generators
// identify the same sites before deciding how a contact can reach them.
class IslandAnchors {
public:
    static constexpr double tip_radius  = 1.35;
    static constexpr double stem_radius = 1.5;
    static constexpr double max_rim_radius = 2.5;
    static Polygon disk(const Point &point, double radius);

    void prepare(const PrintObject &object, const SupportParameters &params);
    size_t size() const { return m_printed_slices.size(); }
    bool trimmed(size_t id) const { return m_printed_slices[id].has_value(); }
    const ExPolygons &slices(const Layer &layer) const;
    Polygons collect(const Layer &layer, const SupportParameters &params, const std::vector<Polygons> &blockers,
                     const std::vector<Polygons> &buildplate_covered, IslandAnchorLayer &sites) const;

private:
    std::vector<std::optional<ExPolygons>> m_printed_slices;
};

} // namespace Slic3r
#endif
