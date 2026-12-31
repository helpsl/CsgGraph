#pragma once

// A round section swept along a smooth path, as its curve: for a host that draws
// tubes from the curve (sized to the screen, its normals exact) instead of from
// the evaluator's triangles. It is the same curve the solid was swept along, not
// a refit: OpenCASCADE's B-spline split at its knots into Bezier segments.

#include <cstdint>
#include <vector>

namespace csg {

struct Tube {
    float radius = 0.0f;
    uint32_t degree = 0; // every segment's; 0: not a tube
    // segmentCount() * (degree + 1) control points, xyz; segment i's last point is
    // segment i + 1's first
    std::vector<float> poles;
    // the arc length at each segment's start, then the whole length (segmentCount() + 1)
    std::vector<float> lengths;
    // the profile's local X at the path's start (square to the first tangent): where
    // the angle round the tube is measured from, as the swept solid's
    float startX[3] = {1.0f, 0.0f, 0.0f};

    bool valid() const { return degree > 0 && !poles.empty(); }
    uint32_t segmentCount() const { return degree ? static_cast<uint32_t>(poles.size() / 3 / (degree + 1)) : 0; }
};

} // namespace csg
