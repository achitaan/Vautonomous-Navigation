#pragma once

#include "core/types.hpp"
#include <memory>

namespace vd {

// The start pose registers the first stereo pair to the route map. Later poses
// come exclusively from images. One owner, one ordered camera stream.
class Vision {
  public:
    Vision(const std::string &runtime, const std::string &python, const std::string &slamRoot);
    ~Vision();
    Vision(const Vision &) = delete;
    Vision &operator=(const Vision &) = delete;
    Observation process(const Frame &, const Pose &start);
    void reset();
    std::vector<Point> landmarks() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace vd
