#pragma once
#include "lane.hpp"

namespace vd::perception {
// Track lateral map registration separately from the camera odometer. The
// driver and all its observations must share the same map coordinates.
class LaneRegistration {
    Point shift, last;
    bool initialized = false;
    double yaw = 0;
    double filteredHeading = 0;
    int lampHits = 0;
    double lastError = 0;
    Pose previous;
    double velocity = 0;
    bool consecutive = false;

  public:
    double rotation() const { return yaw; }
    Point translation() const { return shift; }
    // Call once per 100 ms exposure, even when tracking is invalid.
    double correctTravel(const Pose &raw, bool valid, double requestedSpeed);
    bool update(const Network &, const Pose &, LaneEstimate);
    bool matchBend(const Network &, const Pose &raw, const Frame &);
    bool matchStoppedLamp(const Network &, const Observation &raw);
    void apply(Observation &, std::vector<Point> &landmarks) const;
};
} // namespace vd::perception
