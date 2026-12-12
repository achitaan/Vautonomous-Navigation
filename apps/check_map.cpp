#include "core/driving/driver.hpp"
#include "core/driving/route.hpp"
#include "simulation/world.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace vd;
int main(int argc, char **argv) try {
    if (argc < 2)
        throw std::invalid_argument("Expected a map identifier");
    auto w = loadMap(argv[1]);
    Traffic traffic(w);
    double metres = 0.;
    for (auto &r : w.network.roads)
        for (size_t i = 1; i < r.points.size(); i++)
            metres += driving::distance(r.points[i - 1], r.points[i]);
    std::cout << w.name << " · " << w.bounds[2] - w.bounds[0] << " × " << w.bounds[3] - w.bounds[1]
              << " m · " << w.network.roads.size() << " roads · " << std::fixed << std::setprecision(2)
              << metres / 1000 << " km · " << w.network.destinations.size() << " destinations\n";
    bool valid = true;
    int index = 0;
    for (const auto &dest : w.network.destinations) {
        auto path = driving::plan(w.network, w.spawn, dest.point);
        if (path.points.empty())
            throw std::runtime_error("No directed route to " + dest.name);
        Driver driver(w.network, argc > 2 ? argv[2] : "");
        driver.goal(dest.point);
        Vehicle car;
        car.pose = w.spawn;
        bool arrived = false;
        double peak = 0;
        for (int step = 0; step < 500 + int(path.length() * 3); step++) {
            Observation o;
            o.time = step * .1;
            o.valid = true;
            o.confidence = 1;
            o.ego = car.pose;
            o.visible = 50;
            auto a = driver.step(o);
            car.step(a.speed, a.steer, .1);
            auto error = path.project({car.pose.x, car.pose.y}).error;
            peak = std::max(peak, error);
            if (a.reason == "at destination" && std::abs(car.pose.speed) < .05) {
                arrived = true;
                break;
            }
            if (error > 5)
                break;
        }
        double miss = std::hypot(car.pose.x - dest.point.x, car.pose.y - dest.point.y);
        bool pass = arrived && miss < 2.5 && peak < 2;
        std::cout << "  " << index++ << "  " << dest.name << "   " << path.length() << " m   final "
                  << miss << " m   peak lateral " << peak << " m  " << (pass ? "OK" : "FAIL") << "\n";
        valid &= pass;
    }
    return valid ? 0 : 1;
} catch (const std::exception &e) {
    std::cerr << "Map check failed: " << e.what() << '\n';
    return 2;
}
