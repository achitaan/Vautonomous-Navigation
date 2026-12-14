// The fast sensor and stereo sensor feed the same driver. Only the scorer
// below uses the simulated pose when the stereo sensor is selected.
#include "core/driving/driver.hpp"
#include "core/driving/route.hpp"
#include "core/perception/stereo_state.hpp"
#include "simulation/camera.hpp"
#include <cstring>
#include <optional>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace vd;
using namespace vd::driving;
namespace {
constexpr double dt = .1;
struct Env {
    std::string map;
    World world;
    Driver driver;
    bool traffic, joint;
    double requested = 0., applied = 0.;
    std::unique_ptr<Vision> vision;
    std::optional<World> scenery;
    std::unique_ptr<CameraRig> camera;
    int seed = -1, goal = 0, tick = 0;
    std::optional<Traffic> cars;
    Vehicle car;
    Pose start;
    Route route;
    Projection position;
    perception::StereoState stereo;
    Frame frame;
    Action control;
    std::string outcome;

    Env(const std::string &key, bool actors, const std::string &weights, const std::string &python,
        const std::string &root, bool both)
        : map(key), world(layout(key, false)), driver(world.network, weights), traffic(actors),
          joint(both) {
        if (!python.empty())
            vision = std::make_unique<Vision>("", python, root);
    }
    const Frame &image() {
        if (!camera) {
            scenery.emplace(loadMap(map, seed));
            camera = std::make_unique<CameraRig>(*scenery);
        }
        if (frame.left.empty())
            frame = camera->capture(car.pose, cars->actors, tick * dt, 960, bool(vision));
        return frame;
    }
    Observation ideal() const {
        const auto &p = car.pose;
        Observation o{tick * dt, p, true, 1., {}, {}, {}, 40.};
        for (const auto &a : cars->actors) {
            const auto &q = a.pose;
            if (std::hypot(q.x - p.x, q.y - p.y) <= o.visible)
                o.tracks.push_back({a.id, a.kind, q.x, q.y, q.speed * std::cos(q.yaw),
                                    q.speed * std::sin(q.yaw), a.kind == "person" ? .35 : 1.1, 1., 0.,
                                    tick + 1});
        }
        for (const auto &s : world.props) {
            double dx = s.x - p.x, dy = s.y - p.y;
            if (std::hypot(dx, dy) > o.visible || dx * std::cos(p.yaw) + dy * std::sin(p.yaw) < 0 ||
                std::cos(s.yaw - p.yaw) < .7)
                continue;
            if (s.kind == "signal" || s.kind == "stop" || s.kind == "yield" || s.kind == "speed30" ||
                s.kind == "speed40")
                o.signs.push_back({s.kind == "signal" ? signal(o.time, s.yaw) : s.kind, s.x, s.y});
        }
        return o;
    }
    void observe() {
        frame = {};
        if (vision)
            stereo.update(*vision, image(), world.network, start, applied);
        else
            stereo.obs = ideal();
        control = driver.step(stereo.obs);
    }
    py::tuple sample(double reward, double progress) const {
        // Ground truth is diagnostic only, never appended to SteeringInput.
        const auto target = world.network.destinations[goal].point;
        py::dict info;
        info["time_s"] = tick * dt;
        info["speed_mps"] = car.pose.speed;
        info["steering_rad"] = car.steering;
        info["station_m"] = position.s;
        info["progress_m"] = progress;
        info["goal_distance_m"] = std::hypot(car.pose.x - target.x, car.pose.y - target.y);
        info["cross_track_m"] = position.offset;
        info["route_error_m"] = position.error;
        info["tracking"] = stereo.obs.valid;
        info["outcome"] = outcome;
        info["is_success"] = outcome == "arrived";
        info["speed_reason"] = control.reason;
        info["speed_mode"] = control.mode;
        info["requested_mps"] = requested;
        info["applied_mps"] = applied;
        const auto steering = driver.steeringInput(stereo.obs);
        if (!joint)
            return py::make_tuple(steering, reward, !outcome.empty(), info);

        // Use only the observation vector, never the shadow expert label.
        constexpr Features scale{10, 12, 1, 60, 60, 60, 10, 60, 10, 60, 60, 60, 60, 1.5, 60, 1, 5, 1};
        const auto features = driver.demonstration().x;
        std::vector<float> x(steering.begin(), steering.end());
        for (size_t i = 0; i < features.size(); ++i)
            x.push_back(std::clamp(features[i] / scale[i], -1.f, 1.f));
        x.push_back(float(driver.speedCeiling() / 10.));
        return py::make_tuple(x, reward, !outcome.empty(), info);
    }
    py::tuple reset(int newSeed, int destination, double offset, double yaw) {
        if (newSeed < 0 || destination < 0 || size_t(destination) >= world.network.destinations.size() ||
            !(std::abs(offset) <= 1.) || !(std::abs(yaw) <= .3))
            throw std::invalid_argument("Invalid episode seed, destination, offset or heading");
        if (newSeed != seed)
            camera.reset();
        if (vision && seed >= 0)
            vision->reset();
        seed = newSeed;
        goal = destination;
        tick = 0;
        outcome.clear();
        const auto target = world.network.destinations[goal].point;
        route = plan(world.network, world.spawn, target);
        if (route.length() < .35)
            throw std::invalid_argument("Destination has no drivable route from spawn");
        start = world.spawn;
        start.x -= offset * std::sin(start.yaw);
        start.y += offset * std::cos(start.yaw);
        start.yaw += yaw;
        start.z = elevation(start.x, start.y);
        car = Vehicle{start};
        position = route.project({start.x, start.y}, 0., 12.);
        cars.emplace(world, seed);
        if (!traffic)
            cars->actors.clear();
        driver.reset();
        driver.goal(target);
        stereo = {};
        requested = applied = 0.;
        control = {};
        observe();
        if (!driver.audit().planned)
            throw std::runtime_error("Initial observation failed: " + control.reason);
        return sample(0., 0.);
    }
    py::tuple step(double action, double speed) {
        if (!cars || !outcome.empty())
            throw std::logic_error("Reset before stepping");
        if (!(std::abs(action) <= 1.))
            throw std::invalid_argument("Steering must be finite and within [-1, 1]");
        const double previous = car.steering, station = position.s;
        if (!(std::abs(speed) <= 1.))
            throw std::invalid_argument("Speed must be finite and within [-1, 1]");
        requested = joint ? 5. * (speed + 1.) : control.speed;
        applied = joint ? std::min(requested, driver.speedCeiling()) : requested;
        car.step(applied, action * steeringLock, dt);
        if (traffic)
            cars->step(tick * dt, dt, car.pose);
        ++tick;
        position = route.project({car.pose.x, car.pose.y}, station - 3., station + 12.);
        observe();
        const double progress = position.s - station;
        // Reward forward displacement once, including negative progress. The
        // local projection window prevents jumping ahead across junctions.
        double delta = (car.steering - previous) / dt;
        double reward = progress - .02 - .18 * position.error * position.error - .015 * delta * delta;
        reward -= .01 * (requested - applied);
        if (contact(car.pose, cars->actors, world.props))
            outcome = "collision";
        else if (position.error > 1.8)
            outcome = "departure";
        else if (!stereo.obs.valid)
            outcome = "tracking_lost";
        else if (control.reason == "at destination" && std::abs(car.pose.speed) < .05) {
            auto goalPoint = world.network.destinations[goal].point;
            outcome = std::hypot(car.pose.x - goalPoint.x, car.pose.y - goalPoint.y) <= 1.5
                          ? "arrived"
                          : "missed_goal";
        } else if (!driver.audit().planned && control.reason != "at destination")
            outcome = "planner_halt";
        if (!outcome.empty())
            reward += outcome == "arrived" ? 25. : -40.;
        return sample(reward, progress);
    }
    py::array_t<uint8_t> render() {
        if (!cars)
            throw std::logic_error("Reset before rendering");
        const auto &f = image();
        py::array_t<uint8_t> rgb({f.height, f.width, 3});
        std::memcpy(rgb.mutable_data(), f.left.data(), f.left.size());
        return rgb;
    }
};
} // namespace

PYBIND11_MODULE(_vd_rl, m) {
    py::class_<Env>(m, "Simulator")
        .def(py::init<const std::string &, bool, const std::string &, const std::string &,
                      const std::string &, bool>())
        .def("reset", &Env::reset)
        .def("step", &Env::step)
        .def("render", &Env::render)
        .def("reference",
             [](const Env &e) {
                 std::vector<float> a{float(e.control.steer / steeringLock)};
                 if (e.joint)
                     a.push_back(float(e.control.speed / 5. - 1.));
                 return a;
             })
        .def_property_readonly("destinations", [](const Env &e) {
            std::vector<std::string> names;
            for (const auto &d : e.world.network.destinations)
                names.push_back(d.name);
            return names;
        });
    py::class_<SteeringPolicy>(m, "SteeringPolicy")
        .def(py::init<const std::string &>())
        .def("__call__",
             [](const SteeringPolicy &p, const SteeringInput &x) { return p(x) / steeringLock; });
}
