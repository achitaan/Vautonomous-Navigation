#include "core/driving/driver.hpp"
#include "core/driving/route.hpp"
#include "simulation/world.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <numeric>
#include <stdexcept>
using namespace vd;
using namespace vd::driving;
namespace {
void check(bool ok, const char *msg) {
    if (!ok)
        throw std::runtime_error(msg);
}
Network straight() {
    return {{{0, 1.8}, {80, 1.8}}, {{0, 1, {{0, 1.8}, {80, 1.8}}}}, {}};
}
Observation obs(double time = 0, double x = 0) {
    return {time, {x, 0}, true, .99, {}, {}, {}, 35};
}
void routing() {
    Network n = straight();
    auto a = plan(n, {8, 0}, {60, 0});
    check(std::abs(a.length() - 52.) < 1e-4, "partial direct route");
    check(std::abs(a.at(23).y) < 1e-4, "right lane");
    auto b = plan(n, {74, 3.6, std::numbers::pi}, {42, 3.6});
    check(std::abs(b.length() - 32.) < 1e-4, "opposite lane");
    n.roads.front().oneWay = true;
    check(plan(n, {74, 3.6, std::numbers::pi}, {42, 3.6}).points.empty(), "one way honored");
    check(plan({}, {}, {}).points.empty(), "empty network");
    Network grid;
    grid.nodes = {{0, 1.8}, {20, 1.8}, {50, 1.8}, {75, 1.8}, {20, 32}, {50, 32}};
    for (auto [u, v] : std::vector<std::pair<int, int>>{{0, 1}, {1, 2}, {2, 3}, {1, 4}, {4, 5}, {5, 2}})
        grid.roads.push_back({u, v, {grid.nodes[u], grid.nodes[v]}});
    Driver driver(grid, "");
    driver.goal({68, 0});
    auto image = obs();
    image.tracks = {{5, "barrier", 37, 0, 0, 0, 1., .9}};
    auto direct = driver.step(image);
    check(driver.audit().planned && !driver.audit().detoured, "first observation keeps route");
    image.time = .1;
    auto detour = driver.step(image);
    check(detour.path.size() > direct.path.size() + 50, "blocked downstream link detour");
    check(driver.audit().detoured && driver.audit().length > 68, "detour recorded this frame");
    driver.step(obs(.2));
    check(!driver.audit().detoured, "detour flag is an event");

    // A predicted track can persist while its last real exposure goes stale.
    driver.reset();
    driver.goal({68, 0});
    image.time = 0;
    image.tracks[0].hits = 1;
    driver.step(image);
    image.time = .4;
    image.tracks[0].age = .4;
    driver.step(image);
    check(!driver.audit().detoured, "prediction is not a second sighting");
    image.time = .8;
    image.tracks[0].age = 0;
    ++image.tracks[0].hits;
    driver.step(image);
    check(!driver.audit().detoured, "expired evidence cannot confirm a detour");
    image.time = .9;
    ++image.tracks[0].hits;
    driver.step(image);
    check(driver.audit().detoured, "two fresh sightings permit detour");
    auto p = a.project({15, -2});
    check(std::abs(p.s - 7) < 1e-5 && std::abs(p.offset + 2) < 1e-5, "metric projection");
}
void auditTrail() {
    Driver d(straight(), "");
    auto blank = [&] {
        const auto &a = d.audit();
        return !a.planned && !a.detoured && a.candidates.empty() && a.length == 0 && a.station == 0 &&
               a.shift == 0 && a.look == 0 && a.target.x == 0 && a.target.y == 0 && a.target.z == 0 &&
               a.rememberedCells == 0 && a.rememberedTracks == 0 &&
               std::accumulate(a.votes.begin(), a.votes.end(), 0) == 0 &&
               std::accumulate(a.winningSplits.begin(), a.winningSplits.end(), 0) == 0;
    };
    check(blank(), "no stale audit on construction");
    d.goal({75, 0});
    auto o = obs();
    o.occupied = {{15, -.85}};
    auto cmd = d.step(o);
    const auto &a = d.audit();
    check(a.planned && a.station == 0 && a.length == 75 && a.shift == .35 && a.look == 3,
          "selected local trajectory");
    check(a.rememberedCells == 1 && a.rememberedTracks == 0, "occupancy memory count");
    check(a.candidates.size() == 5 && a.candidates[0].offset == 0 &&
              std::abs(a.candidates[0].clearance - 11.8) < 1e-6 &&
              std::abs(a.candidates[1].score - 23.02) < 1e-6,
          "actual candidate clearances and scores");
    for (const auto &c : a.candidates)
        check(c.allowed && c.score <= a.candidates[1].score, "best permitted candidate");
    check(distance(a.target, cmd.plan.at(6)) < 1e-6, "pure pursuit targets selected path");
    check(std::accumulate(a.votes.begin(), a.votes.end(), 0) == 0, "expert has no forest votes");
    o = obs(.1, 1);
    o.tracks = {{11, "car", 16, 0, 2, 0, 1, 1}};
    d.step(o);
    check(std::abs(a.station - 1) < 1e-6 && a.rememberedCells == 1 && a.rememberedTracks == 1,
          "progress and recent memory");
    check(a.candidates.size() == 5 && a.candidates[0].allowed, "center lane available");
    for (size_t i = 1; i < a.candidates.size(); ++i) {
        const auto &c = a.candidates[i];
        check(!c.allowed && c.clearance == 0 && c.score == 0, "unused offset marked disabled");
    }
    d.step(o);
    check(blank(), "duplicate input clears audit");
    d.step(obs(.2, 2));
    d.goal({3.2, 0});
    check(blank(), "new goal clears previous proposal");
    d.step(obs(.3, 2));
    check(a.look > a.length && std::abs(a.target.x - 3.2) < 1e-6, "target clamped to goal");
    d.reset();
    check(blank(), "reset clears decision audit");
}
// Simulate the false long-range duplicate observed approaching the first
// light. Stale green evidence must not hide a nearer, fresh phase change.
void signalAssociation(const std::string &weights) {
    Network n = {{{0, 1.8}, {50, 1.8}, {120, 1.8}},
                 {{0, 1, {{0, 1.8}, {50, 1.8}}}, {1, 2, {{50, 1.8}, {120, 1.8}}}},
                 {}};
    Driver d(n, weights);
    d.goal({105, 0});
    for (int i = 0; i < 90; ++i) {
        auto o = obs(i * .1, std::min(36.9, .5 * i));
        o.ego.speed = i >= 74 ? 0. : 5.;
        o.visible = 30;
        o.signs = {{i == 0 || i >= 84 ? "green" : "red", i == 0 ? 49.7 : 44.3, -2.8, .95}};
        auto a = d.step(o);
        if (i == 83)
            check(a.speed == 0, "hold near red light");
        if (i == 89)
            check(a.speed > 0, "release after noisy initial lamp detection");
    }
}
void safeguards() {
    Driver d(straight(), "");
    check(d.step(obs()).speed == 0, "no destination");
    d.goal({75, 0});
    check(d.step(obs()).speed > 0, "fresh observation");
    check(d.step(obs()).intervention, "duplicate stamp");
    auto o = obs(.1);
    o.valid = false;
    check(d.step(o).speed == 0, "lost pose");
    check(d.step(obs(1.)).intervention, "stale camera");
    o = obs(1.1);
    o.visible = 0;
    check(d.step(o).speed == 0, "unknown depth");
    o = obs(1.2);
    o.occupied = {{3.8, 0}, {3.83, 0}};
    check(d.step(o).speed == 0 && d.occupied().size() == 1, "blocking stereo observation");
    for (int i = 13; i < 23; ++i)
        d.step(obs(i * .1));
    check(d.occupied().empty(), "old observations expire");
    o = obs(2.3);
    o.tracks = {{1, "person", 5.3, 2.9, 0, -1.2, .4, .9}};
    check(d.step(o).speed == 0, "anticipate pedestrian");
    d.reset();
    d.goal({75, 0});
    o = obs();
    o.signs = {{"red", 7.8, -2.8, .95}};
    check(d.step(o).speed == 0, "red light");
    check(d.step(obs(.1)).speed == 0, "remember red through occlusion");
    o.time = .2;
    o.signs[0].kind = "green";
    check(d.step(o).speed > 0, "green release");
    d.reset();
    d.goal({75, 0});
    o = obs();
    o.signs = {{"stop", 4., -2.8, .95}};
    check(d.step(o).speed == 0, "stop line");
    for (int i = 1; i <= 13; ++i)
        check(d.step(obs(i * .1)).speed == 0, "full dwell");
    check(d.step(obs(1.5)).speed > 0, "release after stop");
    d.reset();
    d.goal({75, 0});
    o = obs();
    o.occupied = {{15, -.85}};
    auto around = d.step(o);
    check(around.steer > 0 && around.speed > 0, "in-lane clearance path");
    for (auto p : around.plan)
        check(std::abs(p.y) <= .61, "do not pass across centreline");
    d.reset();
    d.goal({75, 0});
    o = obs();
    o.tracks = {{3, "barrier", 4., 0, 0, 0, 1., .99}};
    check(d.step(o).speed == 0, "no illegal passing through a full obstruction");
    d.reset();
    d.goal({0, 0});
    check(d.step(obs()).speed == 0, "already there");
}
void learning() {
    Forest model;
    std::vector<Sample> data;
    for (int i = 0; i < 40; ++i) {
        Sample s{};
        s.x[2] = i % 2;
        s.expert = i % 2 ? Decision{WAIT, 0} : Decision{CRUISE, 6};
        data.push_back(s);
    }
    model.fit(data, 3);
    check(model.predict(data[1].x).mode == WAIT, "stop learned");
    check(model.predict(data[0].x).speed == 6, "speed learned");
    auto nonce = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    auto file = std::filesystem::temp_directory_path() / ("vd_driving_model_test_" + nonce + ".txt");
    model.save(file.string());
    Forest copy;
    copy.load(file.string());
    check(copy.predict(data[0].x).speed == 6, "policy round trip");
    std::ofstream(file) << "VD_FOREST_1 500000";
    bool rejected = false;
    try {
        copy.load(file.string());
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    std::filesystem::remove(file);
    check(rejected && copy.predict(data[0].x).speed == 6, "invalid model rejected atomically");

    // Two trees vote for CRUISE using speed. The third votes WAIT using
    // visibility, which must not appear in the winning split counts.
    {
        std::ofstream out(file);
        out << "VD_FOREST_1 3\n";
        for (auto name : attributes)
            out << name << ' ';
        out << "\n3\n0 2 1 2 0 0\n-1 0 -1 -1 0 5\n-1 0 -1 -1 4 0\n"
               "3\n0 1 1 2 0 0\n-1 0 -1 -1 0 7\n-1 0 -1 -1 4 0\n"
               "3\n3 20 1 2 0 0\n-1 0 -1 -1 0 8\n-1 0 -1 -1 4 0\n";
    }
    Driver driver(straight(), file.string());
    std::filesystem::remove(file);
    driver.goal({75, 0});
    const auto &a = driver.audit();
    auto o = obs();
    o.occupied = {{3.8, 0}};
    auto cmd = driver.step(o);
    check(cmd.intervention && cmd.speed == 0 && driver.proposal().speed == 6 &&
              driver.proposal().confidence == 2. / 3.,
          "vote summary describes the proposal before intervention");
    check(a.votes[CRUISE] == 2 && a.votes[WAIT] == 1 && a.winningSplits[0] == 2 &&
              a.winningSplits[3] == 0,
          "only winning paths contribute feature counts");
    o.time = .1;
    o.ego.speed = 3;
    driver.step(o);
    check(a.votes[CRUISE] == 0 && a.votes[WAIT] == 3 && a.winningSplits[0] == 2 &&
              a.winningSplits[3] == 1,
          "votes and winning features are per observation");
    o.valid = false;
    driver.step(o);
    check(!a.planned && a.candidates.empty() && a.votes[WAIT] == 0 && a.winningSplits[3] == 0,
          "tracking failure never replays last vote");
}
// Pure navigation test with perfect poses, without signals, traffic or vision.
void destinations(const std::string &weights) {
    auto n = cedar();
    for (auto &dest : n.destinations) {
        Driver d(n, weights);
        d.goal(dest.point);
        Pose p{-100, -81.8};
        double steer = 0;
        bool reached = false;
        auto path = plan(n, p, dest.point);
        check(!path.points.empty(), "Cedar route reachable");
        check(distance(path.points.back(), dest.point) < 2.5, "snap to selected destination");
        double maxError = 0;
        for (int j = 0; j < 1600; ++j) {
            auto o = obs(j * .1);
            o.ego = p;
            auto a = d.step(o);
            check(std::abs(a.steer) <= .5201 && std::abs(a.steer - steer) < .1001, "steering limits");
            if (a.mode == "ARRIVE" && p.speed < .15) {
                reached = true;
                break;
            }
            steer = a.steer;
            double v = p.speed + std::clamp(a.speed - p.speed, -.5, .25);
            double ds = .05 * (p.speed + v), dyaw = ds * std::tan(steer) / 2.4;
            p.x += ds * std::cos(p.yaw + .5 * dyaw);
            p.y += ds * std::sin(p.yaw + .5 * dyaw);
            p.speed = v;
            p.yaw += dyaw;
            maxError = std::max(maxError, path.project({p.x, p.y}).error);
        }
        std::cout << dest.name << " planned " << path.length() << " m, error " << maxError
                  << " m, reached " << reached << '\n';
        check(reached && maxError < .9, "closed-loop Cedar lane following");
    }
}
} // namespace
int main(int argc, char **argv) {
    try {
        routing();
        auditTrail();
        safeguards();
        signalAssociation(argc == 2 ? argv[1] : "");
        learning();
        destinations("");
        if (argc == 2)
            destinations(argv[1]);
        std::cout << "Driving tests passed\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
