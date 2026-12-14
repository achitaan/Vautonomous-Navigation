#pragma once
#include "registration.hpp"
#include "vision.hpp"

namespace vd::perception {
// One registration history per episode, shared by the native loop and Gym.
struct StereoState {
    Observation obs;
    Pose raw;
    LaneRegistration registration;
    LaneEstimate lane;
    bool matched = false, lampMatched = false, edgeMatched = false;
    double travelCorrection = 0;
    std::vector<Point> landmarks;

    void update(Vision &vision, const Frame &frame, const Network &map, const Pose &start,
                double requestedSpeed) {
        obs = vision.process(frame, start);
        landmarks = vision.landmarks();
        raw = obs.ego;
        const bool reliable = obs.valid && obs.confidence >= .45;
        travelCorrection = registration.correctTravel(raw, reliable, requestedSpeed);
        lane = estimateLane(frame);
        matched = reliable && registration.update(map, raw, lane);
        edgeMatched = !matched && reliable && registration.matchBend(map, raw, frame);
        lampMatched = registration.matchStoppedLamp(map, obs);
        registration.apply(obs, landmarks);
    }
};
} // namespace vd::perception
