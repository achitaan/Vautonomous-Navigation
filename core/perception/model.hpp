#pragma once

#include "core/types.hpp"
#include <array>

namespace vd::perception {

struct StereoFrame {
    std::array<double, 16> pose{};
    int w{}, h{}, inliers{}, features{}, supported{};
    bool valid{};
    std::vector<float> disparity;
    std::vector<float> landmarks;
};

Point project(const Pose &p, double forward, double left, double up = 0);
Pose localize(const Pose &origin, const std::array<double, 16> &pose);
struct Detections {
    std::vector<Track> objects;
    std::vector<Sign> signs;
    std::vector<bool> movingColumns;
    std::vector<float> movingDepth; // nearest detected moving surface per stereo column
};
Detections detect(const Frame &, const StereoFrame &, const Pose &);

class World {
    struct Target {
        Track state;
        double last;
        int clearFrames = 0;
    };
    struct Cell {
        int x{}, y{};
        double seen = -1e9, lastHit = -1e9;
        float odds{}, before{};
        bool occupied{};
    };
    static constexpr int size = 600;
    std::vector<Cell> cells = std::vector<Cell>(size * size);
    std::vector<Target> targets;
    int nextId = 1;
    Cell &cell(int x, int y);
    void track(Observation &, const Detections &, const std::vector<double> &);
    void ray(Point a, Point b, double time, bool obstacle);

  public:
    void update(Observation &, const StereoFrame &, const Detections &);
};

} // namespace vd::perception
