#pragma once
#include "core/types.hpp"
#include <cmath>
#include <limits>

namespace vd::driving {
inline double distance(Point a, Point b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}
inline double angle(Point a, Point b) {
    return std::atan2(b.y - a.y, b.x - a.x);
}
inline double wrap(double a) {
    return std::remainder(a, 2 * std::acos(-1.));
}
inline Point advance(Point a, double yaw, double d) {
    return {a.x + d * std::cos(yaw), a.y + d * std::sin(yaw), a.z};
}
inline Point mix(Point a, Point b, double t) {
    return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
}
struct Projection {
    double s = 0, offset = 0, yaw = 0, error = std::numeric_limits<double>::infinity();
};
struct Route {
    std::vector<Point> points;
    std::vector<double> arc, junctions;
    double length() const { return arc.empty() ? 0 : arc.back(); }
    void append(Point p);
    Point at(double s) const;
    Projection project(Point p, double begin = 0, double end = 1e8) const;
};
Route plan(const Network &, Pose, Point goal, const Point *closure = nullptr);
} // namespace vd::driving
