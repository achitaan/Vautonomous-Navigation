#include "route.hpp"
#include <algorithm>
#include <queue>

namespace vd::driving {
void Route::append(Point p) {
    double d = points.empty() ? 0 : distance(points.back(), p);
    if (!points.empty() && d < 1e-5)
        return;
    arc.push_back(length() + d);
    points.push_back(p);
}
Point Route::at(double s) const {
    if (points.empty())
        return {};
    if (s <= 0)
        return points.front();
    if (s >= length())
        return points.back();
    auto i = std::upper_bound(arc.begin(), arc.end(), s) - arc.begin();
    return mix(points[i - 1], points[i], (s - arc[i - 1]) / (arc[i] - arc[i - 1]));
}
Projection Route::project(Point p, double begin, double end) const {
    Projection result;
    auto first = std::lower_bound(arc.begin(), arc.end(), begin) - arc.begin();
    for (size_t i = std::max<size_t>(1, first); i < points.size() && arc[i - 1] <= end; ++i) {
        auto a = points[i - 1], b = points[i];
        double l = arc[i] - arc[i - 1], dx = (b.x - a.x) / l, dy = (b.y - a.y) / l;
        double t = std::clamp((p.x - a.x) * dx + (p.y - a.y) * dy, 0., l);
        double x = p.x - a.x - t * dx, y = p.y - a.y - t * dy, d2 = x * x + y * y;
        if (d2 < result.error * result.error)
            result = {arc[i - 1] + t, y * dx - x * dy, std::atan2(dy, dx), std::sqrt(d2)};
    }
    return result;
}
namespace {
struct Lane {
    int a, b;
    Route route;
};
void cubic(Route &r, Point a, Point c, Point d, Point b) {
    int count = std::max(1, int(std::ceil(distance(a, b) / .25)));
    for (int i = 1; i <= count; ++i) {
        double t = double(i) / count;
        auto ab = mix(a, c, t), bc = mix(c, d, t), cd = mix(d, b, t);
        r.append(mix(mix(ab, bc, t), mix(bc, cd, t), t));
    }
}
Route offset(const std::vector<Point> &path) {
    Route raw;
    for (size_t i = 0; i < path.size(); ++i) {
        double yaw = angle(path[i ? i - 1 : i], path[std::min(path.size() - 1, i + 1)]);
        raw.append(advance(path[i], yaw - std::acos(-1.) * .5, 1.8));
    }
    // The map samples roads every few metres. Interpolate the lane with
    // shared tangents to avoid a step in steering at each survey point.
    if (raw.points.size() < 3)
        return raw;
    auto &v = raw.points;
    Route out;
    out.append(v.front());
    double incoming = angle(v[0], v[1]);
    for (size_t i = 1; i < v.size(); ++i) {
        Point a = v[i - 1], b = v[i];
        double outgoing = angle(a, v[std::min(i + 1, v.size() - 1)]);
        double l = distance(a, b) / 3;
        auto c = advance(a, incoming, l), d = advance(b, outgoing, -l);
        c.z = mix(a, b, 1. / 3).z;
        d.z = mix(a, b, 2. / 3).z;
        cubic(out, a, c, d, b);
        incoming = outgoing;
    }
    return out;
}
double trim(const Route &r) {
    return std::min(7.8, .45 * r.length());
}
// Use the same connector for any pair of lanes regardless of the start
// or destination station. Cropping a turn preserves its turning radius.
Route connector(const Route &from, const Route &to) {
    double s = from.length() - trim(from), t = trim(to);
    Point a = from.at(s), b = to.at(t);
    double in = angle(from.at(s - .23), from.at(s + .23)), out = angle(to.at(t - .23), to.at(t + .23));
    double chord = distance(a, b);
    // Circular-arc cubic control length expressed in terms of chord and
    // heading change. The shallow entry and exit of the circle use shorter
    // handles than a square junction.
    double arm = chord / (3 * std::pow(std::cos(wrap(out - in) * .25), 2));
    // A right turn runs on the inside of the corner. Hold its tangents
    // slightly longer so the rear axle stays on the paved intersection.
    if (wrap(out - in) < -.4) {
        // Where a left bend feeds a right turn, the chord already cuts
        // across the inside of the old arc. Hold the tangents longer to
        // leave clearance for the controller's preview at the exit.
        double approach = angle(from.at(s - 3.), from.at(s));
        double bend = std::clamp(wrap(in - approach) / .10, 0., 1.);
        arm *= 1.04 + .23 * bend;
    }
    auto c = advance(a, in, arm), d = advance(b, out, -arm);
    Route r;
    r.append(a);
    cubic(r, a, c, d, b);
    return r;
}
void section(Route &out, const Route &in, double lo, double hi) {
    out.append(in.at(lo));
    auto it = std::upper_bound(in.arc.begin(), in.arc.end(), lo);
    for (; it != in.arc.end() && *it < hi; ++it)
        out.append(in.points[it - in.arc.begin()]);
    out.append(in.at(hi));
}
} // namespace
Route plan(const Network &network, Pose pose, Point goal, const Point *closure) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw) ||
        !std::isfinite(goal.x) || !std::isfinite(goal.y))
        return {};
    std::vector<Lane> lanes;
    for (auto &road : network.roads) {
        auto p = road.points;
        if (p.size() < 2 || !std::all_of(p.begin(), p.end(), [](Point q) {
                return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
            }))
            continue;
        auto out = offset(p);
        if (out.length() < .05)
            continue;
        lanes.push_back({road.a, road.b, std::move(out)});
        if (road.oneWay)
            continue;
        std::reverse(p.begin(), p.end());
        lanes.push_back({road.b, road.a, offset(p)});
    }
    if (closure)
        std::erase_if(lanes, [&](auto &lane) { return lane.route.project(*closure).error < 1.25; });
    int n = static_cast<int>(lanes.size()), src = -1;
    double inf = std::numeric_limits<double>::infinity(), best = inf, near = inf, start = 0;
    std::vector<Projection> targets;
    for (int i = 0; i < n; ++i) {
        auto p = lanes[i].route.project({pose.x, pose.y});
        double score = p.error + 4 * std::abs(wrap(p.yaw - pose.yaw));
        if (score < best && p.error <= 4.5 && std::abs(wrap(p.yaw - pose.yaw)) < 1.57) {
            best = score;
            src = i;
            start = p.s;
        }
        targets.push_back(lanes[i].route.project(goal));
        near = std::min(near, targets.back().error);
    }
    // A camera reset or a changed destination can occur while the vehicle
    // is already turning. Match legal connectors as well as lane segments.
    int incoming = -1;
    double committed = 0;
    Point ego{pose.x, pose.y};
    for (int i = 0; i < n; ++i) {
        auto &a = lanes[i];
        if (distance(a.route.points.back(), ego) > 12)
            continue;
        for (int j = 0; j < n; ++j) {
            auto &b = lanes[j];
            if (a.b != b.a || a.a == b.b)
                continue;
            auto turn = connector(a.route, b.route);
            auto q = turn.project(ego);
            double score = q.error + 4 * std::abs(wrap(q.yaw - pose.yaw));
            if (q.error < 1.8 && std::abs(wrap(q.yaw - pose.yaw)) < 1.57 && score + .04 < best) {
                best = score;
                incoming = i;
                committed = q.s;
                src = j;
                start = trim(b.route);
            }
        }
    }
    if (src < 0 || best > 10 || !std::isfinite(near))
        return {};
    // A click close to the centre line may use either direction. Else keep
    // the selected side even if an opposing lane is much cheaper to reach.
    constexpr double sideTolerance = .6;
    constexpr double arrivalTolerance = .75;
    Route route;
    if (incoming >= 0) {
        auto turn = connector(lanes[incoming].route, lanes[src].route);
        auto end = turn.project(goal);
        bool within = end.s >= committed - arrivalTolerance && end.error <= near + sideTolerance;
        double until = within ? std::max(committed, end.s) : turn.length();
        section(route, turn, committed, until);
        double mid = turn.length() * .5;
        if (mid >= committed && mid <= until)
            route.junctions.push_back(mid - committed);
        if (within)
            return route;
    }
    // Dijkstra states carry direction so reversing straight across the centre
    // line is never a legal transition. Handle both partial first/last lanes.
    std::vector<double> cost(n, inf);
    std::vector<int> parent(n, -1), chain;
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    cost[src] = lanes[src].route.length() - start;
    queue.emplace(cost[src], src);
    double total = inf;
    auto consider = [&](int i, int prev, double prefix) {
        auto p = targets[i];
        if (p.error > near + sideTolerance)
            return;
        double score = prefix + p.s + 3 * p.error;
        if (score >= total)
            return;
        chain = {i};
        for (int j = prev; j >= 0; j = parent[j])
            chain.push_back(j);
        std::reverse(chain.begin(), chain.end());
        total = score;
    };
    if (targets[src].s >= start - arrivalTolerance)
        consider(src, -1, -start);
    while (!queue.empty()) {
        auto [d, i] = queue.top();
        queue.pop();
        if (d != cost[i] || d > total)
            continue;
        for (int j = 0; j < n; ++j) {
            if (lanes[i].b != lanes[j].a || lanes[j].b == lanes[i].a)
                continue;
            // If the turn-in point was already missed, do not jump sideways
            // onto a different approach. Continue to a reachable exit.
            auto &from = lanes[i].route;
            if (i == src && start > from.length() - trim(from)) {
                auto q = connector(from, lanes[j].route).project(ego);
                if (q.error > 1.5 || std::abs(wrap(q.yaw - pose.yaw)) > .5)
                    continue;
            }
            consider(j, i, d);
            double next = d + lanes[j].route.length();
            if (next < cost[j]) {
                parent[j] = i;
                cost[j] = next;
                queue.emplace(next, j);
            }
        }
    }
    if (chain.empty())
        return {};
    for (size_t j = 0; j < chain.size(); ++j) {
        auto &lane = lanes[chain[j]].route;
        bool last = j + 1 == chain.size();
        double lo = j ? trim(lane) : start, hi = last ? targets[chain[j]].s : lane.length() - trim(lane);
        if (hi >= lo) {
            for (double s = lo; s < hi; s += .5)
                route.append(lane.at(s));
            route.append(lane.at(hi));
        } else if (last && route.points.empty())
            route.append(lane.at(lo));
        if (last)
            break;
        auto &next = lanes[chain[j + 1]].route;
        auto turn = connector(lane, next);
        double begin = lo > hi ? turn.project(ego).s : 0, end = turn.length();
        if (j + 2 == chain.size() && targets[chain[j + 1]].s < trim(next))
            end = turn.project(goal).s;
        auto mid = turn.length() * .5;
        if (mid >= begin && mid <= end)
            route.junctions.push_back(route.length() + mid - begin);
        section(route, turn, begin, std::max(begin, end));
    }
    return route;
}
} // namespace vd::driving
