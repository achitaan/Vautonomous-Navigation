#include "simulation/world.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>
#include <set>
#include <sstream>
using namespace vd;

int main() {
    auto w = valley();
    assert(w.network.destinations.size() == 5 && w.network.roads.size() == 16);
    std::ostringstream a, b, c;
    writeWorld(a, w);
    writeWorld(b, valley(41));
    writeWorld(c, valley(42));
    assert(a.str() == b.str() && a.str() != c.str());
    int directed = 0;
    for (auto &road : w.network.roads) {
        directed += road.oneWay;
        assert(road.points.size() > 2);
        auto check = [&](int i, Point p) {
            auto start = w.network.nodes.at(i);
            assert(std::hypot(start.x - p.x, start.y - p.y) < 1e-6);
        };
        check(road.a, road.points.front());
        check(road.b, road.points.back());
    }
    assert(directed == 4);
    auto barrier = valley(41, true);
    assert(std::count_if(barrier.props.begin(), barrier.props.end(),
                         [](auto &p) { return p.kind == "barrier"; }) == 3);
    for (int t = 0; t < 48; t++) {
        bool green = std::string_view(signal(t, 0)) == "green";
        assert(green == (t % 24 < 10));
        if (green)
            assert(std::string_view(signal(t, std::numbers::pi / 2)) == "red");
    }
    Vehicle car;
    for (int i = 0; i < 40; i++)
        car.step(10, 0, .1);
    assert(std::abs(car.pose.x + 80) < 1e-6 && std::abs(car.pose.speed - 10) < 1e-6);
    for (int i = 0; i < 13; i++)
        car.step(10, 0, .1, true);
    assert(std::abs(car.pose.speed) < .001 && std::abs(car.pose.x + 73.75) < .001);
    car.step(-5, 1, .1);
    assert(car.pose.speed < 0 && car.pose.yaw < 0 && std::abs(car.steering - .1) < 1e-6);
    bool rejected = false;
    try {
        car.step(0, 0, -1);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    assert(rejected);
    Traffic traffic(w);
    for (int j = 0; j < 900; j++) {
        auto before = traffic.actors;
        traffic.step(.1 * j, .1, car.pose);
        assert(before.size() == 11);
        for (auto &actor : traffic.actors) {
            auto q = before.at(actor.id).pose, p = actor.pose;
            assert(std::isfinite(p.z) && std::isfinite(p.yaw));
            assert(std::hypot(q.x - p.x, q.y - p.y) < .9);
            assert(p.speed >= 0 && p.speed < 8);
        }
    }
    // At the northern junction two cars previously yielded to each other
    // indefinitely. Check both progress and separation as their lanes pass.
    Traffic queue(w);
    for (int j = 0; j < 660; ++j) {
        queue.step(.1 * j, .1, {-200., -230.});
        if (j < 540)
            continue;
        auto a = queue.actors[1].pose, b = queue.actors[7].pose;
        bool clear = false;
        for (double t : {a.yaw, b.yaw})
            for (double axis : {t, t + std::numbers::pi / 2}) {
                auto half = [](double x) {
                    return 2.05 * std::abs(std::cos(x)) + .90 * std::abs(std::sin(x));
                };
                double dist = std::abs((a.x - b.x) * std::cos(axis) + (a.y - b.y) * std::sin(axis));
                clear |= dist > half(axis - a.yaw) + half(axis - b.yaw);
            }
        assert(clear);
    }
    assert(queue.actors[1].pose.x > 10 && queue.actors[7].pose.x < -10);
}
