#pragma once
#include "core/types.hpp"
#include <array>
#include <optional>
#include <ostream>
#include <utility>

namespace vd {
struct Prop {
    std::string kind;
    double x, y, z, w, d, h, yaw;
};
struct Actor {
    int id;
    std::string kind;
    Pose pose; // geometric centre
};
bool contact(const Pose &, const std::vector<Actor> &, const std::vector<Prop> &);
struct World {
    Network network;
    std::vector<Prop> props;
    std::string name, theme = "plain";
    std::array<int, 4> bounds{};
    Pose spawn{-100, -81.8};
    int count = 0;
    std::vector<std::vector<int>> loops;
    std::vector<std::pair<int, std::string>> junctions;
    std::vector<Pose> parked;
    std::optional<Point> walk;
};
double elevation(double x, double y);
Network cedar();
World layout(const std::string &key, bool closure);
World loadMap(const std::string &key, int seed = 41, bool closure = false);
World valley(int seed = 41, bool closure = false);
const char *signal(double t, double yaw);
void writeWorld(std::ostream &, const World &);
void points(std::ostream &, const std::vector<Point> &);
struct Vehicle {
    Pose pose{-100, -81.8, 0, 0, 0, 0};
    double steering = 0, accel = 0;
    void step(double targetSpeed, double targetSteer, double dt, bool emergency = false);
};
class Traffic {
    struct Circuit {
        std::vector<Point> line;
        double s, length, limit, stopUntil = -1, lastStop = -100;
    };
    std::vector<Circuit> routes;
    std::vector<Prop> controls;
    std::optional<Point> crossing;

  public:
    std::vector<Actor> actors;
    explicit Traffic(const World &world, int seed = 41);
    void step(double time, double dt, const Pose &ego);
};
} // namespace vd
