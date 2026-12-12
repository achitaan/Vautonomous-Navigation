#pragma once
#include "core/types.hpp"
#include <ostream>

namespace vd {
struct Prop {
    std::string kind;
    double x,y,z,w,d,h,yaw;
};
struct Actor {
    int id;
    std::string kind;
    Pose pose; // geometric centre
};
struct World {
    Network network;
    std::vector<Prop> props;
};
double elevation(double x,double y);
Network cedar();
World valley(int seed=41, bool closure=false);
const char* signal(double t,double yaw);
void writeWorld(std::ostream&,const World&);
void points(std::ostream&,const std::vector<Point>&);
struct Vehicle {
    Pose pose{-100,-81.8,0,0,0,0};
    double steering=0,accel=0;
    void step(double targetSpeed, double targetSteer, double dt, bool emergency=false);
};
class Traffic {
    struct Circuit {std::vector<Point> line; double s,length,limit,stopUntil=-1,lastStop=-100;};
    std::vector<Circuit> routes;
    std::vector<Prop> controls;
public:
    std::vector<Actor> actors;
    explicit Traffic(const World& world,int seed=41);
    void step(double time, double dt,const Pose& ego);
};
}
