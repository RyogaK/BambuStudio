#ifndef slic3r_ExtrusionLoopSimplify_hpp_
#define slic3r_ExtrusionLoopSimplify_hpp_

#include "ExtrusionEntity.hpp"
#include "PrintConfig.hpp"

namespace Slic3r {

// Support planning and final wall simplification must agree on the vertices
// that can be used for an exact seam split.
inline void simplify_extrusion_loop(ExtrusionLoop &loop, const PrintConfig &config)
{
    const double resolution = scaled<double>(config.resolution.value);
    for (ExtrusionPath &path : loop.paths) {
        if (config.enable_arc_fitting && !config.spiral_mode)
            path.simplify_by_fitting_arc(path.role() == erInternalInfill ? SCALED_SPARSE_INFILL_RESOLUTION : resolution);
        else
            path.simplify(resolution);
    }
}

} // namespace Slic3r

#endif
