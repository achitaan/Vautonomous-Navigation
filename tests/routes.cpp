#include "core/driving/route.hpp"
#include "simulation/world.hpp"
#include <algorithm>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace vd;
using namespace vd::driving;
namespace {
void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
struct DirectedRoad {
    int a, b;
    Pose middle;
};
// An independent start/goal fixture at the middle of each forward lane.
std::vector<DirectedRoad> approaches(const Network &network) {
    std::vector<DirectedRoad> out;
    for (auto &road : network.roads) {
        Route centre;
        for (auto p : road.points)
            centre.append(p);
        double s = centre.length() / 2;
        double yaw = angle(centre.at(s - .1), centre.at(s + .1));
        for (int direction = 0; direction < (road.oneWay ? 1 : 2); ++direction) {
            double heading = yaw + direction * std::numbers::pi;
            auto p = advance(centre.at(s), heading - std::numbers::pi / 2, 1.8);
            out.push_back(
                {direction ? road.b : road.a, direction ? road.a : road.b, {p.x, p.y, heading}});
        }
    }
    return out;
}
// Heading change over a half-metre baseline matches the controller's
// physical curvature scale without measuring individual polyline corners.
double curvature(const Route &r) {
    double maxK = 0;
    for (double s = 0; s + 1 < r.length(); s += .25) {
        auto a = r.at(s), b = r.at(s + .5), c = r.at(s + 1);
        maxK = std::max(maxK, std::abs(wrap(angle(b, c) - angle(a, b))) / .5);
    }
    return maxK;
}
void verify(const std::string &key) {
    auto world = layout(key, false);
    auto &network = world.network;
    auto lanes = approaches(network);
    std::vector<Route> pavement;
    for (const auto &road : network.roads) {
        auto &line = pavement.emplace_back();
        for (auto p : road.points)
            line.append(p);
    }
    int transitions = 0;
    double peak = 0;
    for (auto &a : lanes)
        for (auto &b : lanes) {
            if (a.b != b.a || a.a == b.b)
                continue;
            ++transitions;
            Point goal{b.middle.x, b.middle.y};
            auto r = plan(network, a.middle, goal);
            check(r.junctions.size() == 1 && r.length() > 1, "missing direct legal manoeuvre");
            check(distance(r.at(0), {a.middle.x, a.middle.y}) < .12, "incorrect approach");
            check(distance(r.points.back(), goal) < .12, "incorrect exit lane");
            check(std::abs(wrap(angle(r.at(0), r.at(.5)) - a.middle.yaw)) < .1, "entry heading");
            check(std::abs(wrap(angle(r.at(r.length() - .5), r.points.back()) - b.middle.yaw)) < .1,
                  "exit heading");
            peak = std::max(peak, curvature(r));
            // The route represents the rear axle, not the swept body.
            double j = r.junctions.front();
            for (double s = j - 10; s <= j + 10; s += .2) {
                auto p = r.at(s);
                check(std::any_of(pavement.begin(), pavement.end(),
                                  [&](const Route &line) { return line.project(p).error <= 3.6; }),
                      "rear axle cuts across shoulder");
            }
        }
    check(peak < std::tan(.52) / 2.4, "join exceeds steering limit");
    check(transitions > 0, "no transitions tested");
    int resets = 0;
    for (auto &dest : network.destinations) {
        auto r = plan(network, world.spawn, dest.point);
        check(!r.points.empty() && distance(r.points.back(), dest.point) < 1, "named destination");
        for (auto j : r.junctions)
            for (double delta : {-5., 0., 5.}) {
                double s = j + delta;
                if (s < 0 || s + 1 >= r.length())
                    continue;
                auto p = r.at(s);
                double heading = angle(p, r.at(s + .1));
                auto tail = plan(network, {p.x, p.y, heading}, dest.point);
                check(tail.length() > .5 && distance(tail.at(0), p) < .1, "jump on mid-turn restart");
                check(std::abs(wrap(angle(tail.at(0), tail.at(.5)) - heading)) < .08,
                      "turn reversed on restart");
                check(std::abs(tail.length() + s - r.length()) < .2, "unnecessary loop on restart");
                check(curvature(tail) < std::tan(.52) / 2.4, "tightened turn on restart");
                ++resets;
            }
    }
    std::cout << key << " " << transitions << " transitions, " << resets
              << " turn resets, peak curvature " << peak << " /m\n";
}
void selections() {
    auto cedarMap = layout("cedar", false);
    auto &n = cedarMap.network;
    // A click 70 cm over the divider belongs to the opposing lane. The
    // vehicle has to reach it in the legal direction via the road network.
    auto west = plan(n, cedarMap.spawn, {-35, -79.3});
    check(west.length() > 100 && west.points.back().x < west.at(west.length() - 1).x,
          "wrong side of destination");
    auto centre = plan(n, cedarMap.spawn, {-35, -80});
    check(std::abs(centre.length() - 65) < .01, "centreline click should allow either direction");
    auto arrived = plan(n, {-34.5, -81.8, 0}, {-35, -81.8});
    check(!arrived.points.empty() && arrived.length() == 0,
          "small goal overshoot must not trigger a lap");
    // Crossing from the south to the north circulates counterclockwise
    // through the east side of the traffic circle.
    auto across = plan(n, {1.8, -45, std::numbers::pi / 2}, {1.8, 48});
    check(across.project({13.8, 0}).error < .5 && across.project({-13.8, 0}).error > 10,
          "roundabout direction");
    // The controller can use several decimetres of the available margin
    // while reversing curvature at the north exit. Bound the reference path
    // separately from the measured drift in the closed-loop camera test.
    for (double s = 0; s < across.length(); s += .05) {
        auto q = across.at(s);
        if (q.y > 4 && q.y < 24) {
            double center = std::numeric_limits<double>::infinity();
            for (auto &road : n.roads) {
                Route r;
                for (auto point : road.points)
                    r.append(point);
                center = std::min(center, r.project(q).error);
            }
            check(center < 3.35, "no tracking margin at roundabout exit");
        }
    }
    auto p = across.at(across.junctions.front());
    auto target = across.at(across.junctions.front() + 2);
    auto shortTurn = plan(n, {p.x, p.y, angle(p, across.at(across.junctions.front() + .1))}, target);
    check(std::abs(shortTurn.length() - 2) < .15, "goal within committed turn");
}
} // namespace
int main() {
    try {
        for (auto map : {"cedar", "highlands", "circuit"})
            verify(map);
        selections();
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
