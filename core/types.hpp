#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace vd {
struct Point {
    double x = 0, y = 0, z = 0;
};
struct Pose {
    double x = 0, y = 0, yaw = 0, speed = 0, z = 0, pitch = 0;
}; // rear axle. m, rad, m/s. +pitch uphill
struct Road {
    int a = 0, b = 0;
    std::vector<Point> points;
    bool oneWay = false;
}; // centerline two-way, from node a to b, NEITHER lane offset. each lane 3.6m.
struct Destination {
    std::string name;
    Point point;
};
// Map format convention for roadside controls relative to an approach node.
inline constexpr double mastSetback = 6., mastLateral = 4.6;
struct Network {
    std::vector<Point> nodes;
    std::vector<Road> roads;
    std::vector<Destination> destinations;
};
struct Track {
    int id = 0;
    std::string kind;
    double x = 0, y = 0, vx = 0, vy = 0, radius = 1, confidence = 1;
    double age = 0; // seconds since the last accepted sighting
    int hits = 0;   // distinct exposures that observed this track
}; // map frame, kind car, person, barrier
struct Sign {
    std::string kind;
    double x = 0, y = 0, confidence = 1;
}; // red, green, yellow, stop, yield, speed30, speed40
struct Observation {
    double time = 0;
    Pose ego;
    bool valid = false;
    double confidence = 0;
    std::vector<Track> tracks;
    std::vector<Sign> signs;
    std::vector<Point> occupied; // downsampled obstacle cells, map frame
    double visible = 0;          // m forward
    int inliers = 0, features = 0, supported = 0;
};
struct Action {
    double speed = 0, steer = 0; // target m/s and front wheel rad, positive left
    std::string mode = "STOP", reason;
    bool intervention = false;
    double confidence = 1;
    std::vector<Point> path; // route
    std::vector<Point> plan; // immediate planned motion
};
struct Frame {
    int width = 960, height = 540;
    double time = 0;
    std::vector<uint8_t> left, right;           // RGB8, fx=w/2, centered, .4 m baseline
    std::vector<uint8_t> port, starboard, rear; // optional 320x180 RGB8
};
} // namespace vd
