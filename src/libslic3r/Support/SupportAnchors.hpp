#ifndef slic3r_SupportAnchors_hpp_
#define slic3r_SupportAnchors_hpp_

#include <functional>
#include <optional>
#include <memory>
#include "../ExPolygon.hpp"

namespace Slic3r {
class Layer;
class PrintObject;
class Polyline;
struct SupportParameters;

struct IslandAnchorWall {
    struct Candidate {
        Point  seam, center;
        size_t path_index = 0;
        // A blocked normal may be retried from the side, but must not
        // influence seam choice unless the alternative fits.
        bool   needs_rotation = false;
        bool   endpoint = false;
    };
    // A loop has one movable seam. Open ends and turns each need their own support.
    std::vector<Candidate> seams;
    std::vector<Candidate> points;
    bool closed = false;
    bool infill = false;
    Polygon perimeter;
    double bead_width = 0.;

    // For an edge-only landing the input is already expanded by the bead radius.
    std::optional<Point> supported_seam(const ExPolygons &printed, double gap, double resolution = 0., bool edge_only = false) const;

    static IslandAnchorWall from_path(const Polyline &path, bool loop, double width);
};

struct IslandAnchorLayer {
    std::vector<IslandAnchorWall> walls;
    Polygons keep_out;
    Points model_seams;
    std::vector<bool> floating_islands;
    std::shared_ptr<const ExPolygons> lower_slices;

    void apply_model_contacts(Layer &layer);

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
    bool trimmed(size_t id) const { return bool(m_printed_slices[id]); }
    bool has_trimmed_slices() const {
        return std::any_of(m_printed_slices.begin(), m_printed_slices.end(), [](const auto &slices) { return bool(slices); });
    }
    const ExPolygons &slices(const Layer &layer) const;
    Polygons collect(const Layer &layer, const SupportParameters &params, const std::vector<Polygons> &blockers,
                     const std::vector<Polygons> &buildplate_covered, IslandAnchorLayer &sites) const;

private:
    std::vector<std::shared_ptr<ExPolygons>> m_printed_slices;
};

} // namespace Slic3r
#endif
