#include "core/driving/driver.hpp"
#include "core/perception/stereo_state.hpp"
#include "core/perception/vision.hpp"
#include "gazebo.hpp"
#include "inspector.hpp"
#include "native.hpp"
#include "simulation/camera.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <thread>

using namespace vd;
using namespace std;
using Clock = chrono::steady_clock;
namespace {
const char *flag(bool v) {
    return v ? "true" : "false";
}
string env(const char *name, string fallback) {
    auto v = getenv(name);
    return v ? v : fallback;
}
struct Options {
    int frames = 0, goal = 0, seed = 41, width = 960;
    optional<driving::SteeringPolicy> steering;
    string runtime = "build/live", weights = "", gazebo, control, mapName = env("VD_MAP", "cedar");
    bool manual = false, closure = false, traffic = true, autoplay = false;
    Options(int argc, char **argv) {
        for (int i = 1; i < argc; i++) {
            string arg = argv[i];
            auto value = [&]() {
                if (i + 1 >= argc)
                    throw invalid_argument("missing value: " + arg);
                return string(argv[++i]);
            };
            if (arg == "--manual")
                manual = true;
            else if (arg == "--autonomous")
                manual = false;
            else if (arg == "--closure")
                closure = true;
            else if (arg == "--autoplay")
                autoplay = true;
            else if (arg == "--empty")
                traffic = false;
            else if (arg == "--frames")
                frames = stoi(value());
            else if (arg == "--destination")
                goal = stoi(value());
            else if (arg == "--seed")
                seed = stoi(value());
            else if (arg == "--map")
                mapName = value();
            else if (arg == "--width")
                width = stoi(value());
            else if (arg == "--runtime")
                runtime = value();
            else if (arg == "--rl-steering")
                steering.emplace(value());
            else if (arg == "--policy")
                weights = value();
            else if (arg == "--gazebo")
                gazebo = value();
            else if (arg == "--control")
                control = value();
            else
                throw invalid_argument("unknown option: " + arg);
        }
        if (goal < 0 || frames < 0 || (width != 960 && width != 640))
            throw invalid_argument("invalid options");
    }
};
void poseFields(ostream &s, Pose p) {
    s << "\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.z << ",\"yaw\":" << p.yaw
      << ",\"speed\":" << p.speed << ",\"pitch\":" << p.pitch;
}
struct Controls {
    bool paused = true, manual = false, emergency = false, restart = false, single = false, quit = false;
    int goal = 0, goalCount = 0;
    double throttle = 0, steer = 0;
    Clock::time_point received{};
    string terminal, native;
    void poll(NativeControls *controls) {
        char buf[1024];
        ssize_t n;
        while ((n = read(STDIN_FILENO, buf, sizeof(buf))) > 0)
            terminal.append(buf, n);
        apply(terminal);
        if (controls) {
            native += controls->commands();
            apply(native);
        }
        if (Clock::now() - received > chrono::milliseconds(550))
            steer = throttle = 0;
    }
    void apply(string &partial) {
        while (true) {
            auto end = partial.find('\n');
            if (end == string::npos)
                break;
            istringstream line(partial.substr(0, end));
            partial.erase(0, end + 1);
            string op;
            line >> op;
            if (op == "quit")
                quit = true;
            if (op == "start") {
                paused = false;
                emergency = false;
            }
            if (op == "pause") {
                paused = true;
                throttle = steer = 0;
            }
            if (op == "step") {
                paused = true;
                single = true;
            }
            if (op == "stop") {
                emergency = true;
                paused = false;
                throttle = steer = 0;
            }
            if (op == "reset") {
                restart = true;
                paused = true;
                emergency = single = false;
                throttle = steer = 0;
            }
            if (op == "manual" || op == "auto") {
                manual = op == "manual";
                steer = throttle = 0;
            }
            if (op == "goal") {
                int i;
                if (line >> i && i >= 0 && i < goalCount)
                    goal = i;
            }
            if (op == "keys") {
                int t, w;
                if (line >> t >> w) {
                    throttle = clamp(t, -1, 1);
                    steer = clamp(w, -1, 1);
                    received = Clock::now();
                }
            }
        }
        if (partial.size() > 4096)
            partial.clear();
    }
};
struct Episode : perception::StereoState {
    Vehicle car;
    Traffic traffic;
    Action a;
    double time = 0, latency = 0;
    long long cameraNs = 0;
    int index = 0, selected = -1;
    bool collision = false;
    explicit Episode(const World &w, const Options &opt) : traffic(w, opt.seed) {
        car.pose = w.spawn;
        if (!opt.traffic)
            traffic.actors.clear();
    }
    string snapshot(const Controls &c, const Options &opt, bool detail = true,
                    const Driver *controller = nullptr) const {
        ostringstream s;
        s << fixed << setprecision(4) << "{\"frame\":" << index << ",\"time\":" << time << ",\"ego\":{";
        poseFields(s, car.pose);
        s << "},\"camera_ns\":" << cameraNs << ",\"estimate\":{";
        poseFields(s, obs.ego);
        s << "},\"raw_estimate\":{";
        poseFields(s, raw);
        s << "},\"lane\":{\"valid\":" << flag(lane.valid) << ",\"matched\":" << flag(matched)
          << ",\"offset\":" << lane.offset << ",\"heading\":" << lane.heading
          << ",\"confidence\":" << lane.confidence << ",\"support\":" << lane.support
          << ",\"dx\":" << registration.translation().x << ",\"dy\":" << registration.translation().y
          << ",\"edge_matched\":" << flag(edgeMatched) << ",\"travel_correction\":" << travelCorrection
          << ",\"dyaw\":" << registration.rotation() << ",\"lamp_matched\":" << flag(lampMatched);
        s << "},\"tracking\":" << flag(obs.valid) << ",\"confidence\":" << obs.confidence
          << ",\"visible\":" << obs.visible << ",\"mode\":" << quoted(a.mode)
          << ",\"reason\":" << quoted(a.reason) << ",\"veto\":" << flag(a.intervention)
          << ",\"target\":" << a.speed << ",\"steering\":" << car.steering << ",\"accel\":" << car.accel
          << ",\"probability\":" << a.confidence
          << ",\"policy\":" << quoted(opt.weights.empty() ? "Expert" : "Imitation")
          << ",\"source\":" << quoted(opt.gazebo.empty() ? "CPU" : "Gazebo") << ",\"goal\":" << c.goal
          << ",\"manual\":" << flag(c.manual) << ",\"paused\":" << flag(c.paused)
          << ",\"emergency\":" << flag(c.emergency) << ",\"collision\":" << flag(collision)
          << ",\"latency\":" << latency << ",\"actors\":[";
        bool sep = false;
        for (auto &actor : traffic.actors) {
            if (sep)
                s << ',';
            sep = true;
            s << "{\"kind\":" << quoted(actor.kind) << ",\"id\":" << actor.id << ',';
            poseFields(s, actor.pose);
            s << '}';
        }
        s << "],\"tracks\":[";
        sep = false;
        for (auto &t : obs.tracks) {
            if (sep)
                s << ',';
            sep = true;
            s << "{\"id\":" << t.id << ",\"kind\":" << quoted(t.kind) << ",\"x\":" << t.x
              << ",\"y\":" << t.y << ",\"vx\":" << t.vx << ",\"vy\":" << t.vy
              << ",\"confidence\":" << t.confidence << ",\"age\":" << t.age << ",\"hits\":" << t.hits
              << ",\"radius\":" << t.radius << '}';
        }
        s << "],\"signs\":[";
        sep = false;
        for (auto &t : obs.signs) {
            if (sep)
                s << ',';
            sep = true;
            s << "{\"kind\":" << quoted(t.kind) << ",\"x\":" << t.x << ",\"y\":" << t.y << '}';
        }
        s << "],\"path\":";
        points(s, a.path);
        s << ",\"plan\":";
        points(s, a.plan);
        s << ",\"occupied\":";
        points(s, obs.occupied);
        if (index > 0 && controller)
            writeInspector(s, obs, a, (c.manual || c.emergency) ? nullptr : controller);
        if (opt.steering && !c.manual && !c.emergency) {
            s << R"(,"steering_policy":"VD_STEER_1")";
            if (controller && controller->audit().planned && a.reason != "at destination") {
                auto terms = opt.steering->contributions(controller->steeringInput(obs));
                s << R"(,"steering_terms":[)" << terms[0];
                for (size_t i = 1; i < terms.size(); ++i)
                    s << ',' << terms[i];
                s << ']';
            }
        }
        if (detail) {
            s << ",\"landmarks\":";
            points(s, landmarks);
        }
        s << ",\"features\":" << landmarks.size() << '}';
        return s.str();
    }
};
} // namespace
int main(int argc, char **argv) try {
    Options opt(argc, argv);
    auto world = loadMap(opt.mapName, opt.seed, opt.closure);
    if (size_t(opt.goal) >= world.network.destinations.size())
        throw invalid_argument("unknown map destination");
    unique_ptr<CameraRig> cameras;
    if (opt.gazebo.empty())
        cameras = make_unique<CameraRig>(world);
    string root = env("VSLAM_ROOT", "../Visual-SLAM");
    Vision vision(opt.runtime, env("VSLAM_PYTHON", root + "/.venv/bin/python"), root);
    Driver driver(world.network, opt.weights);
    unique_ptr<Gazebo> gz;
    if (!opt.gazebo.empty())
        gz = make_unique<Gazebo>(opt.gazebo);
    bool interactive = !opt.frames;
    unique_ptr<NativeControls> native;
    if (interactive && !opt.control.empty())
        native = make_unique<NativeControls>(opt.control);
    Controls c;
    c.goalCount = int(world.network.destinations.size());
    c.paused = interactive && !opt.autoplay;
    c.manual = opt.manual;
    c.goal = opt.goal;
    if (interactive)
        fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL, 0) | O_NONBLOCK);
    Episode e(world, opt);
    const Pose start = e.car.pose;
    auto decide = [&]() {
        e.a = driver.step(e.obs);
        if (opt.steering && driver.audit().planned && e.a.reason != "at destination")
            e.a.steer = (*opt.steering)(driver.steeringInput(e.obs));
    };
    auto publish = [&]() {
        auto state = e.snapshot(c, opt, interactive, &driver);
        if (native)
            native->publish(state);
        cout << state << '\n' << flush;
    };
    int remaining = opt.frames;
    bool lastPause = false, lastManual = c.manual;
    while (true) {
        auto began = Clock::now();
        if (interactive)
            c.poll(native.get());
        if (c.quit)
            break;
        bool reset = c.restart;
        c.restart = false;
        if (reset) {
            e = Episode(world, opt);
            driver.reset();
            vision.reset();
        }
        bool changed = e.selected != c.goal || c.manual != lastManual || c.paused != lastPause;
        if (e.selected != c.goal || c.manual != lastManual) {
            if (c.manual != lastManual)
                driver.reset();
            driver.goal(world.network.destinations[c.goal].point);
            e.selected = c.goal;
            // Replan against the last camera observation before moving. This
            // also updates the route map while the world clock is paused.
            if (e.index > 0 && !c.emergency) {
                if (c.manual) {
                    e.a = {};
                    e.a.mode = "MANUAL";
                    e.a.reason = "keyboard";
                } else
                    decide();
            }
        }
        lastPause = c.paused;
        lastManual = c.manual;
        if (e.index > 0 && c.paused && !c.single) {
            if (changed)
                publish();
            this_thread::sleep_for(chrono::milliseconds(25));
            continue;
        }
        c.single = false;
        // Commands consumed before stepping, including emergency and deadman.
        if (c.manual) {
            e.a = {};
            e.a.mode = "MANUAL";
            e.a.reason = "keyboard";
            e.a.speed = c.throttle > 0 ? 8 * c.throttle : 3 * c.throttle;
            e.a.steer = c.steer * .52;
        }
        if (c.emergency) {
            e.a = {};
            e.a.reason = "emergency stop";
            e.a.intervention = true;
        }
        if (e.index > 0) {
            if (!gz)
                e.car.step(e.a.speed, e.a.steer, .1, c.emergency);
            if (opt.traffic)
                e.traffic.step(e.time, .1, e.car.pose);
            e.time += .1;
        }
        Frame f;
        if (gz) {
            f = gz->next(e.a, e.snapshot(c, opt), e.car.pose, e.index == 0);
            e.time = f.time;
            e.cameraNs = gz->timestamp() + llround(f.time * 1e9);
            e.car.steering = gz->steeringEstimate();
            e.car.pose.z = elevation(e.car.pose.x, e.car.pose.y);
        } else
            f = cameras->capture(e.car.pose, e.traffic.actors, e.time, opt.width);
        e.update(vision, f, world.network, start, e.a.speed);
        if (!c.manual && !c.emergency)
            decide();
        e.collision |= contact(e.car.pose, e.traffic.actors, world.props);
        e.latency = chrono::duration<double, milli>(Clock::now() - began).count();
        ++e.index;
        publish();
        if (!interactive &&
            (--remaining == 0 || (e.a.reason == "at destination" && abs(e.car.pose.speed) < .05)))
            break;
        if (interactive) {
            if ((e.a.reason == "at destination" || c.emergency) && abs(e.car.pose.speed) < .05 &&
                !c.paused) {
                c.paused = true;
                lastPause = true;
                publish();
            }
            this_thread::sleep_until(began + chrono::milliseconds(100));
        }
    }
    return 0;
} catch (const exception &e) {
    cerr << "Driving runtime: " << e.what() << endl;
    return 1;
}
