#ifndef slic3r_AnchoredStart_hpp_
#define slic3r_AnchoredStart_hpp_

#include "../ExtrusionEntity.hpp"
#include "../ExPolygon.hpp"

namespace Slic3r {

// A floating island keeps the limit for every wall and fill. On an existing
// island, follow only a supported start to the first lower model boundary.
// A change of extrusion role does not start another approach.
class AnchoredStart {
public:
    AnchoredStart(bool floating, bool anchored, const ExPolygons *lower, const std::vector<BoundingBox> *boxes = nullptr)
        : m_floating(floating), m_lower(anchored && !floating ? lower : nullptr), m_boxes(boxes) {}

    bool active() const { return m_floating || m_lower; }
    bool local() const { return m_lower != nullptr; }

    // Use the actual emitted move, including its fitted arc. The distance
    // is in mm from its start. A hit also ends the limit for later moves.
    double take(const Point &a, const Point &b, const ArcSegment *arc = nullptr)
    {
        if (!m_lower)
            return m_floating ? std::numeric_limits<double>::infinity() : 0.;
        double first = std::numeric_limits<double>::infinity();
        const BoundingBox box = arc ? BoundingBox(arc->center, arc->center).inflated(coord_t(std::ceil(arc->radius))) :
                                      BoundingBox(a.cwiseMin(b), a.cwiseMax(b));
        for (size_t i = 0; i < m_lower->size(); ++i) {
            if (m_boxes && i < m_boxes->size() && !box.overlap((*m_boxes)[i]))
                continue;
            const ExPolygon &island = (*m_lower)[i];
            for (size_t j = 0; j < island.num_contours(); ++j) {
                const Polygon &poly = island.contour_or_hole(j);
                if (arc)
                    first = std::min(first, arc_intersection(*arc, poly));
                else {
                    Point hit;
                    if (poly.first_intersection(Line(a, b), &hit))
                        first = std::min(first, (hit - a).cast<double>().norm());
                }
            }
        }
        if (std::isfinite(first))
            m_lower = nullptr;
        return first * SCALING_FACTOR;
    }

    static double limit(double normal, double first_layer)
    {
        return first_layer > 0. ? std::min(normal, first_layer) : normal;
    }

    static Point split_point(const Point &from, const Point &to, double length, double lead, const ArcSegment *arc)
    {
        if (!arc)
            return lerp(from, to, lead / length);
        const double angle = (arc->direction == ArcDirection::Arc_Dir_CCW ? 1. : -1.) *
                             lead / (arc->radius * SCALING_FACTOR);
        return arc->center + (Eigen::Rotation2Dd(angle) * (from - arc->center).cast<double>()).cast<coord_t>();
    }

private:
    static double arc_intersection(const ArcSegment &arc, const Polygon &poly)
    {
        double first = std::numeric_limits<double>::infinity();
        const Vec2d start = (arc.start_point - arc.center).cast<double>();
        const double sign = arc.direction == ArcDirection::Arc_Dir_CCW ? 1. : -1.;
        for (size_t i = 0; i < poly.points.size(); ++i) {
            const Vec2d a = (poly.points[i] - arc.center).cast<double>();
            const Vec2d d = (poly.points[(i + 1) % poly.points.size()] - poly.points[i]).cast<double>();
            const double dd = d.squaredNorm();
            if (dd == 0.)
                continue;
            // Project the center onto the edge, then test both crossings
            // against the finite edge and the directed sweep of the arc.
            const double t = -a.dot(d) / dd;
            const double h2 = arc.radius * arc.radius - (a + t * d).squaredNorm();
            if (h2 < 0.)
                continue;
            const double dt = std::sqrt(h2 / dd);
            for (double u : {t - dt, t + dt}) {
                if (u < 0. || u > 1.)
                    continue;
                const Vec2d v = a + u * d;
                double angle = std::atan2(sign * (start.x() * v.y() - start.y() * v.x()), start.dot(v));
                if (angle < 0.)
                    angle += 2. * PI;
                const double length = angle * arc.radius;
                if (length <= arc.length)
                    first = std::min(first, length);
            }
        }
        return first;
    }

    bool m_floating;
    const ExPolygons *m_lower;
    const std::vector<BoundingBox> *m_boxes;
};

} // namespace Slic3r
#endif
