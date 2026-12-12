#include "apps/fortress_rack.hpp"
#include "core/driving/driver.hpp"
#include "core/driving/route.hpp"
#include "core/perception/registration.hpp"
#include "simulation/world.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace vd;
using namespace vd::driving;
namespace {
void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
Network straight() {
    return {{{0, 1.8}, {100, 1.8}}, {{0, 1, {{0, 1.8}, {100, 1.8}}}}, {}};
}
void changeGoal() {
    Driver driver(straight(), "");
    driver.goal({65, 0});
    Observation o{0, {15, .65, .17, 2.}, true, 1., {}, {}, {}, 35};
    Action a;
    for (int i = 0; i < 5; ++i) {
        o.time = .1 * i;
        a = driver.step(o);
    }
    check(std::abs(a.steer) > .2, "steering fixture");
    driver.goal({80, 0});
    auto next = driver.step(o);
    check(!next.path.empty() && next.steer == a.steer && next.path.back().x == 80,
          "steering reset on paused reroute");
    check(driver.step(o).reason == "stale camera observation", "stale replay after reroute");
    driver.reset();
    driver.goal({65, 0});
    o = {0, {15, 0}, true, 1., {}, {{"red", 22.8, -2.8, .97}}, {}, 35};
    check(driver.step(o).speed == 0, "red stop before changing goal");
    o.signs.clear();
    driver.goal({80, 0});
    check(driver.step(o).speed == 0, "forgot occluded red on same approach");
    // An unreliable distant stop and a close reading of the same sign
    // must produce one stop at the close reading, not an early second stop.
    driver.reset();
    driver.goal({80, 0});
    o = {0, {0, 0}, true, 1., {}, {{"stop", 36, -2.8, .9}}, {}, 35};
    driver.step(o);
    o.signs[0].x = 49;
    for (int i = 1; i <= 90; ++i) {
        o.time = i * .1;
        o.ego.x = i * .5;
        auto a = driver.step(o);
        if (i == 64)
            check(a.speed > 1.5, "phantom stop line");
        if (i == 90)
            check(a.speed == 0, "missed near stop");
    }
}
void blindCorner() {
    Driver d(straight(), "");
    d.goal({75, 0});
    Observation o{0, {18, 0}, true, 1., {{3, "car", 23.35, 0, .04, .02, 1.05, .95, 0, 1}}, {}, {}, 35};
    for (int i = 0; i < 12; ++i) {
        o.time = .1 * i;
        o.tracks.front().hits = i + 1;
        d.step(o);
    }
    o.tracks.clear();
    for (int i = 12; i <= 32; ++i) {
        o.time = .1 * i;
        auto a = d.step(o);
        check(a.speed == 0, "blind area released a confirmed obstruction");
    }
    o.time = 3.3;
    o.tracks = {{3, "car", 23.35, 4., .04, .02, 1.05, .95, 0, 13}};
    check(d.step(o).speed > 0, "fresh evidence should clear the old position");
}
void terminalSteering() {
    Driver driver(straight(), "");
    driver.goal({70, 0});
    Observation o{0, {60, 0}, true, 1, {}, {}, {}, 35};
    driver.step(o);
    for (double offset : {1., .8, .6, .4, .3, .1, 0., -.05}) {
        o.time += .1;
        o.ego = {70 - offset, .08, .01, offset};
        auto a = driver.step(o);
        check(std::abs(a.steer) < .075, "near-goal full lock");
        if (offset <= .3)
            check(a.speed == 0 && a.steer == 0, "stationary steering");
    }
}
void registration() {
    auto map = straight();
    perception::LaneRegistration reg;
    // Drifting north on an eastbound road. Corrections cannot reveal the
    // vehicle's longitudinal position, and must preserve object bearings.
    Pose raw{25, .8};
    perception::LaneEstimate paint{true, 7., 0., 0., .93, 21};
    check(reg.update(map, raw, paint), "valid lane match");
    check(std::abs(reg.translation().y + .1) < 1e-6, "bounded correction");
    for (int i = 0; i < 30; ++i)
        reg.update(map, raw, paint);
    check(std::abs(reg.translation().y + .8) < .001 && reg.translation().x == 0,
          "cross-track correction");
    Observation o{0, raw, true, .95, {{1, "car", 32, .8}}, {{"red", 47, .8}}, {{27, .8}}, 35};
    std::vector<Point> landmarks{{35, .8}};
    reg.apply(o, landmarks);
    for (double y : {o.ego.y, o.tracks[0].y, o.signs[0].y, o.occupied[0].y, landmarks[0].y})
        check(std::abs(y) < .001, "different observation frames");
    auto before = reg.translation();
    check(!reg.update(map, raw, {}) && !reg.update(map, {90, 0}, paint) &&
              !reg.update(map, {25, .8, 1.57}, paint),
          "bad match around junction or crossing");
    map.roads.push_back(map.roads[0]);
    check(!reg.update(map, raw, paint) && before.y == reg.translation().y, "ambiguous road match");
    reg = {};
    check(reg.update(straight(), {65, 2.9, std::acos(-1.)}, paint) && reg.translation().y > .09,
          "opposing lane sign");
}
void bearing() {
    perception::LaneRegistration reg;
    auto map = straight();
    perception::LaneEstimate paint{true, 7., 0., 0., .96, 30};
    const double yaw = .054;
    Pose raw{12, .5, yaw, 5};
    for (int i = 0; i < 60; ++i) {
        raw.x += .5 * std::cos(yaw);
        raw.y += .5 * std::sin(yaw);
        check(reg.update(map, raw, paint), "lost straight bearing");
    }
    check(std::abs(reg.rotation() + yaw) < .001, "lane heading drift");
    for (int i = 0; i < 40; ++i) {
        raw.x += .5 * std::cos(yaw);
        raw.y += .5 * std::sin(yaw);
        check(!reg.update(map, raw, {}), "blank image used as paint");
    }
    Observation o{0,
                  raw,
                  true,
                  .99,
                  {{1, "car", raw.x + 5 * std::cos(yaw), raw.y + 5 * std::sin(yaw), 3 * std::cos(yaw),
                    3 * std::sin(yaw)}},
                  {},
                  {},
                  35};
    std::vector<Point> landmarks;
    reg.apply(o, landmarks);
    check(std::abs(o.ego.y) < .03 && std::abs(o.ego.yaw) < .001, "drift through paint gap");
    check(std::abs(o.tracks[0].x - o.ego.x - 5) < .01 && std::abs(o.tracks[0].y - o.ego.y) < .01 &&
              std::abs(o.tracks[0].vy) < .001,
          "track rotation");
}
void stoppedLamp() {
    // Stationary Highlands exposure at t=17.9. The mast was seen 2.17 m
    // behind the standard setback, with the correct lateral bearing.
    auto w = layout("highlands", false);
    Observation o{0, {-15.7912, -81.592, -.0156}, true, 1., {}, {{"red", -8.171, -84.404, .94}}, {}, 28};
    perception::LaneRegistration reg;
    for (int i = 0; i < 4; ++i)
        check(!reg.matchStoppedLamp(w.network, o), "unconfirmed lamp");
    o.signs.front().kind = "green";
    check(!reg.matchStoppedLamp(w.network, o), "green lamp alignment");
    o.signs.front().kind = "red";
    o.ego.speed = 4;
    for (int i = 0; i < 15; ++i)
        check(!reg.matchStoppedLamp(w.network, o), "alignment while moving");
    o.ego.speed = 0;
    for (int i = 0; i < 60; ++i) {
        double before = reg.translation().x;
        reg.matchStoppedLamp(w.network, o);
        check(std::abs(reg.translation().x - before) <= .08001, "abrupt lamp correction");
    }
    std::vector<Point> landmarks;
    reg.apply(o, landmarks);
    check(std::abs(o.ego.x + 13.9131) < .35 && o.ego.y == -81.592, "longitudinal drift at red");
    check(std::abs(o.signs[0].x - o.ego.x - 7.6202) < .001, "lamp relative distance changed");
}
void travel() {
    perception::LaneRegistration reg;
    Pose raw{0, 0, std::acos(-1.) / 2};
    check(reg.correctTravel(raw, true, 0) == 0, "travel on first image");
    for (int i = 0; i < 25; ++i) {
        raw.y += .05 * (std::min(i * .25, 5.) + std::min((i + 1) * .25, 5.));
        check(std::abs(reg.correctTravel(raw, true, 5.)) < 1e-8, "biased correct stereo motion");
    }
    raw.y += .4;
    check(std::abs(reg.correctTravel(raw, true, 5.) - .06) < 1e-8, "bounded scale correction");
    check(std::abs(reg.translation().x) < 1e-8 && std::abs(reg.translation().y - .06) < 1e-8,
          "forward axis");
    check(reg.correctTravel(raw, true, 5.) == 0, "frozen position");
    raw.y += .2;
    check(reg.correctTravel(raw, true, 5.) == 0, "speed disagreement");
    raw.y += .4;
    check(reg.correctTravel(raw, false, 5.) == 0, "lost tracking");
    raw.y += .4;
    check(reg.correctTravel(raw, true, 5.) == 0, "reacquired tracking");
    check(std::abs(reg.translation().y - .06) < 1e-8, "integrated during tracking gap");
}
void rack() {
    FortressRack rack;
    for (int i = 0; i < 30; ++i) {
        double angle = rack.command(8., .013);
        check(std::abs(angle) < .025 && std::abs(rack.estimate()) < .02, "launch steering spike");
    }
    check(std::abs(rack.estimate() - .013) < .001, "steady-state steering");
    for (int i = 0; i < 50; ++i) {
        check(std::abs(rack.command(0., 0.)) < 1e-8, "rack moving at rest");
    }
    check(std::abs(rack.estimate()) < .001, "rack did not centre");
}
// Deterministic controller test using a kinematic rear axle and the
// modelled Fortress rack. The observation is ideal here to isolate lag
// from localization. Real-camera results are scored separately.
double drive(const Network &map, Pose p, Point goal) {
    Driver driver(map, "");
    driver.goal(goal);
    FortressRack rack;
    Route route = plan(map, p, goal);
    double peak = 0, last = 0;
    for (int i = 0; i < 500 + 4 * route.length(); ++i) {
        Observation o{.1 * i, p, true, 1., {}, {}, {}, 50};
        auto a = driver.step(o);
        check(std::abs(a.steer - last) <= .10001 && std::abs(a.steer) <= .52, "unbounded steering");
        last = a.steer;
        double angle = rack.estimate();
        check(std::abs(rack.command(a.speed, a.steer)) <= .52, "unbounded bridge command");
        double v = std::clamp(a.speed, p.speed - .6, p.speed + .25);
        double ds = .05 * (v + p.speed);
        double yawStep = ds * std::tan(.5 * (angle + rack.estimate())) / 2.4;
        p.x += ds * std::cos(p.yaw + .5 * yawStep);
        p.y += ds * std::sin(p.yaw + .5 * yawStep);
        p.yaw = wrap(p.yaw + yawStep);
        p.speed = v;
        auto error = route.project({p.x, p.y}).error;
        peak = std::max(peak, error);
        if (a.reason == "at destination" && v < .05) {
            check(distance({p.x, p.y}, goal) < 1.1, "missed destination");
            return peak;
        }
    }
    throw std::runtime_error("steering test timed out");
}
} // namespace
int main() try {
    changeGoal();
    blindCorner();
    terminalSteering();
    registration();
    bearing();
    stoppedLamp();
    travel();
    rack();
    for (double side : {-1., 1.})
        check(drive(straight(), {10, side * .20, side * .025, 8}, {85, 0}) < .45, "weaving");
    for (auto key : {"cedar", "highlands", "circuit"}) {
        auto w = layout(key, false);
        for (auto &dest : w.network.destinations) {
            double peak = drive(w.network, w.spawn, dest.point);
            std::cout << key << " " << dest.name << " peak error " << peak << " m\n";
            check(peak < .45, "turn tracking");
        }
    }
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
