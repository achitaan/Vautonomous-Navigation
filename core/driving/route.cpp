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
Route offset(const std::vector<Point> &path) {
    Route r;
    for (size_t i = 0; i < path.size(); ++i) {
        double yaw = angle(path[i ? i - 1 : i], path[std::min(path.size() - 1, i + 1)]);
        r.append(advance(path[i], yaw - std::acos(-1.) * .5, 1.8));
    }
    return r;
}
// Round transitions with tangent-continuous cubic curves. The control arms
// shrink for short road segments and expand for wider left turns.
void join(Route &r, const Route &next, double s) {
    auto a = r.points.back(), b = next.at(s);
    double incoming = angle(r.at(r.length() - .6), a), outgoing = angle(b, next.at(s + .6));
    double arm = .39 * distance(a, b);
    Point c = advance(a, incoming, arm), d = advance(b, outgoing, -arm);
    double entry = r.length();
    for (int i = 1; i <= 30; ++i) {
        double t = i / 30.;
        auto ab = mix(a, c, t), bc = mix(c, d, t), cd = mix(d, b, t);
        r.append(mix(mix(ab, bc, t), mix(bc, cd, t), t));
    }
    r.junctions.push_back(.5 * (entry + r.length()));
}
} // namespace
Route plan(const Network &network, Pose pose, Point goal, const Point *closure) {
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
        if (score < best) {
            best = score;
            src = i;
            start = p.s;
        }
        targets.push_back(lanes[i].route.project(goal));
        near = std::min(near, targets.back().error);
    }
    if (src < 0 || best > 10 || !std::isfinite(near))
        return {};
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
        if (p.error > near + 1.9)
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
    if (targets[src].s >= start - .3)
        consider(src, -1, -start);
    while (!queue.empty()) {
        auto [d, i] = queue.top();
        queue.pop();
        if (d != cost[i] || d > total)
            continue;
        for (int j = 0; j < n; ++j) {
            if (lanes[i].b != lanes[j].a || lanes[j].b == lanes[i].a)
                continue;
            consider(j, i, d);
            double next = d + lanes[j].route.length();
            if (next < cost[j]) {
                parent[j] = i;
                cost[j] = next;
                queue.emplace(next, j);
            }
        }
    }
    Route route;
    for (size_t j = 0; j < chain.size(); ++j) {
        auto &lane = lanes[chain[j]].route;
        double lo = j == 0 ? start : 0, hi = j + 1 == chain.size() ? targets[chain[j]].s : lane.length();
        double trim = std::clamp(.45 * (hi - lo), 0., 7.6);
        if (j)
            lo += trim;
        if (j + 1 < chain.size())
            hi -= trim;
        if (j)
            join(route, lane, lo);
        for (double s = lo; s < hi; s += .5)
            route.append(lane.at(s));
        route.append(lane.at(hi));
    }
    return route;
}
} // namespace vd::driving
