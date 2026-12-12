// Independent replay scorer. Only Frame and the fixed launch pose enter Vision.
#include "core/driving/driver.hpp"
#include "core/perception/vision.hpp"
#include "simulation/camera.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace vd;
using Clock = std::chrono::steady_clock;
double ms(Clock::time_point begin, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

int main(int argc, char **argv) {
    if (argc < 6) {
        std::cerr << "Usage: benchmark PYTHON VISUAL_SLAM OUTPUT.csv WIDTH clear|dropout|traffic [N] "
                     "[JPEG_DIR]\n";
        return 1;
    }
    int width = std::stoi(argv[4]), n = argc >= 7 ? std::stoi(argv[6]) : 164;
    std::string mode = argv[5];
    if (mode != "traffic" && mode != "clear" && mode != "dropout")
        throw std::invalid_argument("mode");
    std::ofstream out(argv[3]);
    if (!out)
        throw std::runtime_error("open results csv");
    out << "i,truth_x,truth_y,valid,x,y,yaw,speed,confidence,visible,occupied,lane_cells,tracks,car_"
           "error,signs,render_ms,vision_ms,shadow_speed,shadow_mode\n";
    World scene = valley(41);
    CameraRig rig(scene);
    Pose start{-100, -81.8, 0};
    Driver driver(scene.network, std::string{});
    driver.goal({-35, -81.8});
    Vision vision(argc >= 8 ? argv[7] : "", argv[1], argv[2]);
    for (int i = 0; i < n; ++i) {
        double t = .1 * i;
        Pose pose = start;
        pose.x = std::min(-35., start.x + .4 * i);
        std::vector<Actor> actors;
        if (mode == "traffic")
            actors.push_back({1, "car", {-40 - .4 * i, -78.2, std::numbers::pi}});
        auto a = Clock::now();
        Frame f = rig.capture(pose, actors, t, width, true);
        if (mode == "dropout" && i == 80) {
            std::fill(f.left.begin(), f.left.end(), 0);
            std::fill(f.right.begin(), f.right.end(), 0);
        }
        auto b = Clock::now();
        auto o = vision.process(f, start);
        auto c = Clock::now();
        auto action = driver.step(o);
        int cells = 0;
        for (const auto &hit : o.occupied) {
            if (std::abs(hit.y - pose.y) < 1.08 && hit.x > pose.x && hit.x < pose.x + 25)
                ++cells;
        }
        double carError = -1;
        if (!actors.empty())
            for (auto &obj : o.tracks) {
                auto &gt = actors.front().pose;
                if (obj.kind != "car")
                    continue;
                double err = std::hypot(obj.x - gt.x, obj.y - gt.y);
                if (carError < 0 || err < carError)
                    carError = err;
            }
        out << i << ',' << pose.x << ',' << pose.y << ',' << o.valid << ',' << o.ego.x << ',' << o.ego.y
            << ',' << o.ego.yaw << ',' << o.ego.speed << ',' << o.confidence << ',' << o.visible << ','
            << o.occupied.size() << ',' << cells << ',' << o.tracks.size() << ',' << carError << ',';
        for (auto &s : o.signs)
            out << s.kind << ';';
        out << ',' << ms(a, b) << ',' << ms(b, c) << ',' << action.speed << ',' << action.mode
            << std::endl;
    }
}
