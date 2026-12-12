#pragma once

#include "core/types.hpp"

namespace vd::perception {

// Local lane center in the rear-axle frame. At x=preview meters forward,
// offset is y in meters (+left), heading the tangent in radians (+left).
// support counts scanlines with both a center marking and right edge.
struct LaneEstimate {
    bool valid = false;
    double preview = 7., offset = 0, heading = 0, confidence = 0;
    int support = 0;
};

// Stateless, RGB8 left optical view only. No map, SLAM pose or actor input.
LaneEstimate estimateLane(const Frame &frame);

} // namespace vd::perception
