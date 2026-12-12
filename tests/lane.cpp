// Camera-only lane observation tests. Geometry and position are fixtures
// for the renderer and scorer. Only left-image pixels enter estimateLane.
#include "core/perception/registration.hpp"
#include "simulation/camera.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace vd;
using perception::estimateLane;

void require(bool condition, const char *reason) {
    if (!condition)
        throw std::runtime_error(reason);
}

struct Score {
    int count = 0, accepted = 0;
    double maxY = 0, maxYaw = 0, dy2 = 0, da2 = 0;
    void measure(const Frame &f, double y, double yaw) {
        auto lane = estimateLane(f);
        ++count;
        if (!lane.valid)
            return;
        ++accepted;
        double dy = std::abs(lane.offset - y);
        double da = std::abs(lane.heading - yaw);
        maxY = std::max(dy, maxY);
        maxYaw = std::max(da, maxYaw);
        dy2 += dy * dy;
        da2 += da * da;
    }
    void report(const char *name) const {
        std::cout << name << " accepted " << accepted << "/" << count << " RMS offset (m) "
                  << std::sqrt(dy2 / std::max(accepted, 1)) << " RMS heading (rad) "
                  << std::sqrt(da2 / std::max(accepted, 1)) << " max errors " << maxY << " " << maxYaw
                  << std::endl;
    }
};

void straight() {
    auto world = valley();
    CameraRig rig(world);
    Score score;
    for (int width : {640, 960})
        for (double y : {-.8, -.3, .0, .5, .8})
            for (double yaw : {-.1, 0., .1}) {
                for (double x : {-95., -93., -91.}) {
                    Frame f = rig.capture({x, -81.8 + y, yaw}, {}, 0, width, false);
                    f.right.clear();
                    score.measure(f, (-y - 7. * std::sin(yaw)) / std::cos(yaw), -yaw);
                }
            }
    score.report("Straight");
    require(score.accepted >= .85 * score.count, "insufficient straight coverage");
    require(score.maxY < .11 && score.maxYaw < .035, "incorrect straight estimate");
    Frame f = rig.capture({-95, -81.8}, {}, 0, 960, false);
    auto lane = estimateLane(f);
    require(lane.valid && lane.support >= 7 && std::abs(lane.offset) < .065, "center alignment");
    // Neither edge on its own can identify the intended driving lane.
    auto oneEdge = f;
    for (int v = 0; v < f.height; ++v)
        std::fill_n(oneEdge.left.begin() + 3 * f.width * v, 3 * f.width / 2, 75);
    require(!estimateLane(oneEdge).valid, "unpaired white boundary");
    auto reversed = f;
    for (int v = 0; v < f.height; ++v)
        for (int u = 0; u < f.width / 2; ++u)
            for (int channel = 0; channel < 3; ++channel)
                std::swap(reversed.left[(v * f.width + u) * 3 + channel],
                          reversed.left[(v * f.width + f.width - 1 - u) * 3 + channel]);
    require(!estimateLane(reversed).valid, "opposite-direction paint order");
    // A bright stop line crossing the approach invalidates local guidance.
    auto crossing = f;
    for (int v = 390; v < 428; ++v)
        std::fill_n(crossing.left.begin() + 3 * (v * f.width + 190), 3 * 520, 234);
    require(!estimateLane(crossing).valid, "transverse paint");
    // An isolated interruption can be bridged from the remaining paint.
    auto interrupted = f;
    for (int v = 365; v < 380; ++v)
        std::fill_n(interrupted.left.begin() + 3 * f.width * v, 3 * f.width, 74);
    require(estimateLane(interrupted).valid, "short paint gap");
    std::fill(f.left.begin(), f.left.end(), 120);
    require(!estimateLane(f).valid, "featureless road");
    f.left.clear();
    require(!estimateLane(f).valid, "malformed frame");
}

void traffic() {
    auto world = valley();
    CameraRig rig(world);
    Score score;
    for (int i = 48; i <= 76; i += 2) {
        auto frame =
            rig.capture({-100 + .4 * i, -81.8}, {{1, "car", {-40 - .4 * i, -78.2, std::numbers::pi}}},
                        .1 * i, 960, false);
        score.measure(frame, 0, 0);
    }
    score.report("Oncoming car");
    require(score.accepted >= 12 && score.maxY < .10 && score.maxYaw < .025,
            "do not center on a passing vehicle");
    auto blocked = rig.capture({-100, -81.8}, {{1, "car", {-94, -81.8}}}, 0, 960, false);
    require(!estimateLane(blocked).valid, "do not infer a lane through an occluding lead car");
}

// A road centered on radius R. The driving lane radius for a left turn
// is R+1.8. The vehicle begins at the origin tangent to its lane.
void bends() {
    Score score;
    for (double radius : {-110., -55., -35., 35., 55., 110.}) {
        World world;
        world.bounds = {-45, -45, 45, 45};
        Road road;
        for (int i = -45; i <= 55; i++) {
            double a = i * .5 / radius;
            road.points.push_back({radius * std::sin(a), 1.8 + radius * (1 - std::cos(a)), 0});
        }
        world.network.roads.push_back(road);
        CameraRig rig(world);
        for (double drift : {-.55, .0, .55}) {
            double r = radius + 1.8;
            score.measure(rig.capture({0, drift}, {}, 0, 960, false),
                          r * (1 - std::sqrt(1 - 49 / (r * r))) - drift, std::asin(7. / r));
        }
    }
    score.report("Bends");
    require(score.accepted >= 12 && score.maxY < .16 && score.maxYaw < .055, "incorrect bend estimate");
}

// Closed-loop sign and scale check. The vehicle pose enters the camera
// renderer and the final scorer only. Steering sees the observed pixels.
void recover() {
    auto world = valley();
    CameraRig camera(world);
    for (double drift : {-.8, .8}) {
        Vehicle vehicle;
        vehicle.pose = world.spawn;
        vehicle.pose.y += drift;
        vehicle.pose.yaw = drift * .1;
        int accepted = 0;
        double squaredError = 0;
        for (int i = 0; i < 100; ++i) {
            auto frame = camera.capture(vehicle.pose, {}, .1 * i, 640, false);
            auto lane = estimateLane(frame);
            accepted += lane.valid;
            double x = lane.preview, y = lane.offset;
            double steer = std::atan2(4.8 * y, x * x + y * y);
            vehicle.step(lane.valid ? 5. : 0., lane.valid ? steer : 0., .1);
            if (i >= 60) {
                double e = vehicle.pose.y - world.spawn.y;
                squaredError += e * e;
            }
        }
        double rms = std::sqrt(squaredError / 40);
        std::cout << "Recover from " << drift << " m, last 40 frames RMS " << rms << " m" << std::endl;
        require(accepted >= 95 && vehicle.pose.x - world.spawn.x > 40 && rms < .055,
                "steer toward lane center using local paint");
    }
}

void roundaboutEdge() {
    auto world = layout("cedar", false);
    CameraRig camera(world);
    // Drive along the north-east quadrant. Introduce drift only in the
    // odometer. The pixels must identify the affected side of the bend.
    for (double dy : {-.65, .65}) {
        perception::LaneRegistration reg;
        int matches = 0;
        for (int i = 0; i < 19; ++i) {
            double a = .12 + .03 * i;
            Pose p{13.8 * std::cos(a), 13.8 * std::sin(a), a + std::numbers::pi / 2, 4.2};
            auto f = camera.capture(p, {}, .1 * i, 960, false);
            Pose raw = p;
            raw.y += dy;
            auto old = reg.translation();
            matches += reg.matchBend(world.network, raw, f);
            auto q = reg.translation();
            require(std::hypot(old.x - q.x, old.y - q.y) <= .10001, "abrupt edge correction");
            raw.yaw += std::numbers::pi;
            require(!reg.matchBend(world.network, raw, f), "opposing edge accepted");
            std::fill(f.left.begin(), f.left.end(), 100);
            require(!reg.matchBend(world.network, p, f), "blank image accepted as road edge");
        }
        auto q = reg.translation();
        std::cout << "Edge drift " << dy << " matches " << matches << " correction " << q.x << " " << q.y
                  << std::endl;
        require(matches >= 2 && std::abs(dy + q.y) < .47, "one-way edge correction");
    }
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        Frame f;
        int max;
        std::string magic;
        std::ifstream input(argv[i], std::ios::binary);
        input >> magic >> f.width >> f.height >> max;
        require(magic == "P6" && max == 255 && f.width > 0 && f.width <= 4096 && f.height > 0 &&
                    f.height <= 2160,
                "expected a binary PPM frame");
        input.get();
        f.left.resize(3 * f.width * f.height);
        input.read(reinterpret_cast<char *>(f.left.data()), f.left.size());
        require(bool(input), "truncated frame");
        auto a = estimateLane(f);
        std::cout << argv[i] << " valid " << a.valid << " offset " << a.offset << " heading "
                  << a.heading << " confidence " << a.confidence << " support " << a.support
                  << std::endl;
    }
    if (argc == 1) {
        straight();
        bends();
        traffic();
        recover();
        roundaboutEdge();
    }
}
