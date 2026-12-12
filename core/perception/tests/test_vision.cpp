// Standalone CPU regression checks. No simulator headers or scene metadata.
#include "core/perception/model.hpp"
#include "core/perception/vision.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace vd;
using namespace vd::perception;

void check(bool condition, const char *reason) {
    if (!condition)
        throw std::runtime_error(reason);
}

void patch(Frame &f, int x, int y, int w, int h, std::array<uint8_t, 3> c) {
    for (int j = y; j < y + h; ++j)
        for (int i = x; i < x + w; ++i)
            for (int k = 0; k < 3; ++k)
                f.left[(j * f.width + i) * 3 + k] = c[k];
}

void models() {
    Pose p{17, 2, .9, 0, 3, .08};
    auto a = localize(p, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
    check(std::hypot(a.x - p.x, a.y - p.y) < 1e-9 && std::abs(a.pitch - p.pitch) < 1e-8,
          "optical registration");
    // 90 degrees left about the rear axle. The optical center moves.
    a = localize({}, {0, 0, -1, -2.3, 0, 1, 0, 0, 1, 0, 0, -2.7, 0, 0, 0, 1});
    check(std::hypot(a.x, a.y) < 1e-9 && std::abs(a.yaw - std::acos(-1.) * .5) < 1e-9,
          "rotating camera lever arm");
    StereoFrame s;
    s.w = 480;
    s.h = 270;
    s.disparity.assign(s.w * s.h, -1);
    Frame f;
    f.left.resize(f.width * f.height * 3, 135);
    patch(f, 570, 150, 20, 60, {12, 12, 12});
    patch(f, 574, 155, 12, 12, {250, 22, 22});
    patch(f, 380, 276, 90, 38, {32, 92, 224});
    patch(f, 625, 235, 11, 85, {215, 35, 195});
    patch(f, 702, 164, 44, 56, {253, 253, 253});
    std::string digits[7] = {"11111011111", "00001010001", "00001010001", "11111010001",
                             "00001010001", "00001010001", "11111011111"};
    for (int y = 0; y < 7; ++y)
        for (int x = 0; x < 11; ++x)
            if (digits[y][x] == '1')
                patch(f, 708 + x * 3, 181 + y * 3, 3, 3, {5, 5, 5});
    auto m = detect(f, s, {});
    check(m.objects.size() == 2, "visual road users");
    check(m.signs.size() == 2, "visual controls");
    check(m.signs[0].kind == "red" && m.signs[1].kind == "speed30", "lamp and digits");
    patch(f, 708, 181, 15, 21, {253, 253, 253});
    patch(f, 708, 181, 3, 12, {5, 5, 5});
    patch(f, 720, 181, 3, 21, {5, 5, 5});
    patch(f, 708, 190, 15, 3, {5, 5, 5});
    check(detect(f, s, {}).signs.at(1).kind == "speed40", "read different digits");
    unsetenv("VD_NO_MEMORY");
    World map;
    Detections d;
    d.objects.push_back({0, "car", 11, 1});
    for (int v = 120; v < 165; v++)
        for (int u = 180; u < 300; u++)
            s.disparity[v * s.w + u] = 12;
    Observation o;
    map.update(o, s, d);
    check(o.tracks.size() == 1, "new track");
    check(o.occupied.empty(), "require two independent observations");
    setenv("VD_NO_MEMORY", "1", 1);
    World transient;
    Observation now;
    transient.update(now, s, {});
    check(!now.occupied.empty(), "ablation admits current measurement");
    now = {};
    now.time = .1;
    auto unknown = s;
    unknown.disparity.assign(s.w * s.h, -1);
    transient.update(now, unknown, {});
    check(now.occupied.empty(), "ablation discards past geometry");
    unsetenv("VD_NO_MEMORY");
    o = {};
    o.time = .1;
    d.objects[0].x += .5;
    map.update(o, s, d);
    check(o.tracks.at(0).id == 1 && o.tracks[0].vx > .2, "track motion");
    check(!o.occupied.empty() && std::abs(o.occupied[0].x - 10.5) < .11, "metric occupied range");
    o = {};
    o.time = 1.;
    s.disparity.assign(s.w * s.h, -1);
    map.update(o, s, {});
    check(o.tracks.empty() && !o.occupied.empty() && o.visible == 0, "unknown is not free");
    o = {};
    o.time = 5;
    map.update(o, s, {});
    check(o.occupied.empty(), "stale cells expire");
}

// A rectified random-dot stereogram with 6 m range. A blank pair induces
// loss without supplying a pose or depth image to the estimator.
Frame makeFrame() {
    Frame f;
    f.left.resize(f.width * f.height * 3);
    f.right.resize(f.left.size());
    std::mt19937 rng(9);
    for (int y = 0; y < f.height; y += 4)
        for (int x = 0; x < f.width; x += 4) {
            auto c = static_cast<uint8_t>(rng() % 210);
            patch(f, x, y, 4, 4, {c, c, c});
        }
    for (int i = 0; i < f.width * f.height; ++i)
        if (i % f.width >= 32)
            for (int k = 0; k < 3; ++k)
                f.right[(i - 32) * 3 + k] = f.left[i * 3 + k];
    return f;
}

void worker(const char *python, const char *root, const char *runtime) {
    Vision vision(runtime, python, root);
    auto f = makeFrame();
    Pose start{2, -3, .1};
    auto first = vision.process(f, start);
    check(first.valid && !vision.landmarks().empty(), "stereo initialization");
    bool rejected = false;
    try {
        vision.process(f, start);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    check(rejected, "duplicate timestamp rejected");
    auto second = f;
    second.time = .1;
    auto again = vision.process(second, Pose{300, 700, .6});
    check(again.valid && std::abs(again.ego.x - start.x) < .05, "start pose is not live odometry");
    second.time = .2;
    second.left.assign(second.left.size(), 0);
    second.right.assign(second.right.size(), 0);
    auto lost = vision.process(second, {});
    check(!lost.valid && lost.tracks.empty() && lost.occupied.empty(), "loss suppresses fusion");
    f.time = .3;
    check(vision.process(f, {}).valid, "visual recovery");
    vision.reset();
    check(vision.landmarks().empty(), "map reset");
    f.time = 0;
    check(std::abs(vision.process(f, {}).ego.x) < 1e-9, "new origin");
}

int main(int argc, char **argv) {
    models();
    if (argc == 4)
        worker(argv[1], argv[2], argv[3]);
    std::cout << "Perception tests passed" << std::endl;
}
