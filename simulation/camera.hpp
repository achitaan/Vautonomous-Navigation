#pragma once
#include "world.hpp"
namespace vd {
// CPU pinhole model for deterministic closed-loop testing without a GPU.
class CameraRig {
    const World &world;
    const int xmin, ymin, width, height;
    std::vector<unsigned char> surface;
    void draw(std::vector<uint8_t> &, const Pose &, const std::vector<Actor> &, double time,
              double forward, double left, double yaw, int width, int height) const;

  public:
    explicit CameraRig(const World &);
    Frame capture(const Pose &, const std::vector<Actor> &, double time, int width = 960,
                  bool surround = true) const;
};
} // namespace vd
