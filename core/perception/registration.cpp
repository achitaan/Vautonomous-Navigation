#include "registration.hpp"
#include <algorithm>
#include <cmath>

namespace vd::perception {
// Away from known landmarks, longitudinal stereo scale error can accumulate
// enough to start a turn late. Blend in a rate-limited speed prediction only
// when two actual camera poses agree with that prediction. At 10 Hz the
// nominal limits are +2.5 and -5 m/s². Never integrate on a tracking loss,
// a frozen image or a large disagreement (e.g. slip or a blocked wheel).
double LaneRegistration::correctTravel(const Pose &raw, bool valid, double speed) {
    valid = valid && std::isfinite(raw.x + raw.y + raw.yaw);
    const double v = velocity;
    velocity += std::clamp(speed - velocity, -.5, .25);
    const double travel = .05 * (v + velocity);
    const bool usable = consecutive && valid && travel > .05;
    const Pose from = previous;
    previous = raw;
    consecutive = valid;
    if (!usable)
        return 0;
    const double mid = from.yaw + .5 * std::remainder(raw.yaw - from.yaw, 2 * std::acos(-1.));
    const double c = std::cos(mid), s = std::sin(mid);
    const double forward = c * (raw.x - from.x) + s * (raw.y - from.y);
    if (forward < .01 || std::abs(forward - travel) > .15)
        return 0;
    // Limit the gain to 6 cm per frame. Neither lateral motion nor heading
    // can be inferred from the requested speed.
    const double step = std::clamp(.7 * (travel - forward), -.06, .06);
    const double x = step * c, y = step * s;
    shift.x += x * std::cos(yaw) - y * std::sin(yaw);
    shift.y += y * std::cos(yaw) + x * std::sin(yaw);
    return step;
}

bool LaneRegistration::update(const Network &map, const Pose &raw, LaneEstimate lane) {
    if (!std::isfinite(raw.x + raw.y + raw.yaw))
        return false;
    // Carry the last reliable alignment through unpainted turns. Rotate
    // increments about the rear axle, never about an arbitrary map origin.
    double dx = raw.x - last.x, dy = raw.y - last.y;
    if (initialized && std::hypot(dx, dy) < 4 && yaw != 0) {
        shift.x += (std::cos(yaw) - 1) * dx - std::sin(yaw) * dy;
        shift.y += std::sin(yaw) * dx + (std::cos(yaw) - 1) * dy;
    }
    initialized = true;
    last = {raw.x, raw.y};
    if (!lane.valid || !(lane.confidence >= .65))
        return false;
    const double c = std::cos(raw.yaw + yaw), s = std::sin(raw.yaw + yaw);
    const double x = raw.x + shift.x + lane.preview * c - lane.offset * s;
    const double y = raw.y + shift.y + lane.preview * s + lane.offset * c;
    // Paint at a junction may represent a different branch. The steering
    // controller follows the planned connector through those gaps instead.
    for (const auto &p : map.nodes)
        if (std::hypot(x - p.x, y - p.y) < 8)
            return false;
    const double hx = std::cos(raw.yaw + yaw + lane.heading),
                 hy = std::sin(raw.yaw + yaw + lane.heading);
    Point correction;
    double heading = 0;
    bool straight = false;
    bool found = false;
    for (const auto &road : map.roads) {
        if (road.oneWay)
            continue;
        double best = 1.75;
        Point candidate;
        double residual = 0;
        bool parallel = false;
        for (size_t i = 1; i < road.points.size(); ++i) {
            auto a = road.points[i - 1], b = road.points[i];
            double length = std::hypot(b.x - a.x, b.y - a.y);
            if (length < 1e-6)
                continue;
            double tx = (b.x - a.x) / length, ty = (b.y - a.y) / length;
            double dot = hx * tx + hy * ty;
            if (std::abs(dot) < std::cos(.14))
                continue;
            double along = (x - a.x) * tx + (y - a.y) * ty;
            if (along < -.25 || along > length + .25)
                continue;
            // Right-hand traffic. Constrain only the lane normal. A stripe
            // carries no information about position along the road.
            double cross = (y - a.y) * tx - (x - a.x) * ty + std::copysign(1.8, dot);
            if (std::abs(cross) < best) {
                best = std::abs(cross);
                double step = std::clamp(.25 * cross, -.10, .10);
                candidate = {step * ty, -step * tx};
                // Estimate heading drift only on locally straight stretches.
                // A curved road couples the tangent to unknown along-road error.
                auto a0 = road.points[i > 1 ? i - 2 : 0];
                auto b1 = road.points[std::min(i + 1, road.points.size() - 1)];
                parallel = std::abs((a0.y - a.y) * tx - (a0.x - a.x) * ty) < .01 &&
                           std::abs((b1.y - b.y) * tx - (b1.x - b.x) * ty) < .01;
                residual = std::atan((hx * ty - hy * tx) / dot);
            }
        }
        if (best < 1.75) {
            if (found)
                return false; // ambiguous parallel roads
            found = true;
            correction = candidate;
            heading = residual;
            straight = parallel;
        }
    }
    if (straight && lane.confidence >= .80 && raw.speed > 1.) {
        filteredHeading += .18 * (yaw + heading - filteredHeading);
        // Ignore small differences within the measurement noise. A sustained
        // 0.03 rad error would consume 0.9 m of lateral margin over 30 m.
        if (yaw != 0 || std::abs(filteredHeading) > .03)
            yaw = std::clamp(yaw + std::clamp(filteredHeading - yaw, -.006, .006), -.12, .12);
    }
    shift.x += correction.x;
    shift.y += correction.y;
    return found;
}

// Paint cannot constrain distance travelled on a straight road. At a
// standstill a close camera detection can instead be matched to the map's
// standard junction setback. No signal state or actor pose from the simulator.
bool LaneRegistration::matchStoppedLamp(const Network &map, const Observation &o) {
    auto reject = [&] {
        lampHits = 0;
        return false;
    };
    if (!o.valid || o.confidence < .45 || std::abs(o.ego.speed) > .08)
        return reject();
    bool found = false;
    double error = 0;
    Point axis;
    for (const auto &sign : o.signs) {
        if (sign.kind != "red" || sign.confidence < .8)
            continue;
        double dx = sign.x - o.ego.x, dy = sign.y - o.ego.y;
        double range = std::hypot(dx, dy);
        if (!(range > 5 && range < 12))
            continue;
        double x = o.ego.x + shift.x + std::cos(yaw) * dx - std::sin(yaw) * dy;
        double y = o.ego.y + shift.y + std::sin(yaw) * dx + std::cos(yaw) * dy;
        for (const auto &road : map.roads) {
            auto &v = road.points;
            if (road.oneWay || v.size() < 2)
                continue;
            for (bool forward : {true, false}) {
                Point end = forward ? v.back() : v.front();
                Point prev = forward ? v[v.size() - 2] : v[1];
                double t = std::atan2(end.y - prev.y, end.x - prev.x);
                if (std::cos(t - o.ego.yaw - yaw) < std::cos(.18))
                    continue;
                double tx = std::cos(t), ty = std::sin(t);
                double along = (end.x - x) * tx + (end.y - y) * ty - mastSetback;
                double side = (end.y - y) * tx - (end.x - x) * ty - mastLateral;
                if (std::abs(along) > 3 || std::abs(side) > .75)
                    continue;
                if (found)
                    return reject();
                axis = {tx, ty};
                error = along;
                found = true;
            }
        }
    }
    if (!found)
        return reject();
    if (std::abs(error - lastError) > .3)
        lampHits = 0;
    lastError = error;
    if (++lampHits < 5 || std::abs(error) < .5)
        return false;
    double step = std::clamp(error * .15, -.08, .08);
    shift.x += step * axis.x;
    shift.y += step * axis.y;
    return true;
}

void LaneRegistration::apply(Observation &o, std::vector<Point> &landmarks) const {
    double c = std::cos(yaw), s = std::sin(yaw);
    auto rotate = [=](double &x, double &y) {
        double a = c * x - s * y;
        y = s * x + c * y;
        x = a;
    };
    auto move = [&](auto &p) {
        if (yaw != 0) {
            p.x -= o.ego.x;
            p.y -= o.ego.y;
            rotate(p.x, p.y);
            p.x += o.ego.x;
            p.y += o.ego.y;
        }
        p.x += shift.x;
        p.y += shift.y;
    };
    for (auto &p : o.tracks) {
        move(p);
        rotate(p.vx, p.vy);
    }
    for (auto &p : o.signs)
        move(p);
    for (auto &p : o.occupied)
        move(p);
    for (auto &p : landmarks)
        move(p);
    o.ego.x += shift.x;
    o.ego.y += shift.y;
    o.ego.yaw = std::remainder(o.ego.yaw + yaw, 2 * std::acos(-1.));
}
} // namespace vd::perception
