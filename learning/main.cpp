// Closed-loop *synthetic observation* experiments. No rendering, image
// processing or simulator pose topics are involved. The same Driver class
// used online is run here on procedurally generated surrogate observations.
#include "core/driving/driver.hpp"
#include "core/driving/route.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <stdexcept>

using namespace vd;
using namespace vd::driving;
namespace fs = std::filesystem;
namespace {
constexpr double dt = .1;
constexpr std::array scenes{"cruise",     "bend",  "stop",    "light", "follow",
                            "pedestrian", "yield", "barrier", "fog",   "dropout"};
using Model = std::shared_ptr<const Forest>;

struct Scenario {
    int id, type;
    Network road;
    Route lane;
    double line, release, visible, carSpeed, crossTime;
    explicit Scenario(int seed) : id(seed), type(seed % scenes.size()) {
        std::mt19937 rng(seed);
        auto sample = [&](double a, double b) {
            return std::uniform_real_distribution<double>(a, b)(rng);
        };
        double length = sample(66, 105), amplitude = type == 1 ? sample(5, 9) : sample(-1.5, 1.5);
        double span = type == 1 ? sample(45, 62) : 85.;
        Road segment{0, 1, {}};
        for (int i = 0; i <= 120; ++i) {
            double x = length * i / 120., k = 2 * std::numbers::pi / span;
            Point p{x, amplitude * (1 - std::cos(k * x)) * .5};
            double yaw = std::atan(.5 * amplitude * k * std::sin(k * x));
            lane.append(p);
            segment.points.push_back(advance(p, yaw + std::numbers::pi / 2, 1.8));
        }

        line = sample(31, 44);
        release = sample(9.5, 14.5);
        visible = sample(29, 39);
        carSpeed = sample(2.6, 5.7);
        crossTime = sample(5.5, 8.);
        if (type == 2 || type == 3 || type == 6) {
            size_t k = std::lower_bound(lane.arc.begin(), lane.arc.end(), line + (type == 6 ? 0 : 6)) -
                       lane.arc.begin();
            auto &points = segment.points;
            road.nodes = {points.front(), points[k], points.back()};
            road.roads = {{0, 1, {points.begin(), points.begin() + k + 1}},
                          {1, 2, {points.begin() + k, points.end()}}};
        } else {
            road.nodes = {segment.points.front(), segment.points.back()};
            road.roads = {segment};
        }
    }
    double heading(double s) const { return angle(lane.at(s - .4), lane.at(s + .4)); }
    Observation observe(Pose p, double now, double progress) const {
        bool lost = type == 9 && now >= 4 && now < 5;
        double range = type == 8 && now > 3 && now < 10 ? 9 : visible;
        Observation obs{now, p, !lost, lost ? 0. : .92, {}, {}, {}, range};
        auto sign = [&](const char *kind, double s) {
            if (s - progress > range || s < progress)
                return;
            auto q = advance(lane.at(s), heading(s) - std::numbers::pi / 2, 2.8);
            obs.signs.push_back({kind, q.x, q.y, .93});
        };
        if (type == 2)
            sign("stop", line);
        if (type == 3)
            sign(now < release ? "red" : "green", line);
        if (type == 6)
            sign("yield", line - 5);
        if (type == 0)
            sign("speed40", 10);
        if (type == 4) {
            double s = 13 + now * carSpeed;
            if (s < lane.length() - .5 && s - progress < range) {
                auto q = lane.at(s);
                double t = heading(s);
                obs.tracks.push_back(
                    {1, "car", q.x, q.y, carSpeed * std::cos(t), carSpeed * std::sin(t), 2., .95});
            }
        } else if ((type == 5 || type == 6) && std::abs(line - progress) < range) {
            double t = heading(line) + std::numbers::pi / 2, v = type == 5 ? 1.35 : 4.;
            auto q = advance(lane.at(line), t, v * (now - crossTime));
            obs.tracks.push_back({2, type == 5 ? "person" : "car", q.x, q.y, v * std::cos(t),
                                  v * std::sin(t), type == 5 ? .36 : 1.9, .96});
        } else if (type == 7 && now < release && line - progress < range) {
            auto q = lane.at(line);
            obs.occupied.push_back(q);
            obs.tracks.push_back({3, "barrier", q.x, q.y, 0, 0, .4, .95});
        }
        return obs;
    }
};
struct Metrics {
    int frames = 0, veto = 0, events = 0, labels = 0, matched = 0;
    bool arrived = false, collision = false, rule = false, lane = false;
    double distance = 0, maxOffset = 0, absError = 0, clearance = 1e6;
    bool success() const { return arrived && !collision && !rule && !lane; }
};
using Dataset = std::vector<Sample>;
Metrics run(const Scenario &sc, Model model, Dataset *rows = nullptr, std::ostream *csv = nullptr,
            const char *source = "") {
    Driver driver(sc.road, model);
    driver.goal(sc.lane.points.back());
    Pose p;
    double steer = 0, stopped = 0, longest = 0;
    Metrics result;
    bool prevVeto = false;
    for (int i = 0; i < 450; ++i) {
        double t = i * dt;
        auto pos = sc.lane.project({p.x, p.y});
        Observation obs = sc.observe(p, t, pos.s);
        auto action = driver.step(obs);
        ++result.frames;
        result.veto += action.intervention;
        result.events += action.intervention && !prevVeto;
        prevVeto = action.intervention;
        if (obs.valid) {
            auto demo = driver.demonstration();
            auto raw = driver.proposal();
            ++result.labels;
            result.matched += raw.mode == demo.expert.mode;
            result.absError += std::abs(raw.speed - demo.expert.speed);
            if (rows)
                rows->push_back(demo);
            if (csv) {
                *csv << source << ',' << sc.id << ',' << scenes[sc.type] << ',' << i;
                for (float f : demo.x)
                    *csv << ',' << f;
                *csv << ',' << modes[demo.expert.mode] << ',' << demo.expert.speed << ','
                     << modes[raw.mode] << ',' << raw.speed << ',' << action.speed << ','
                     << action.intervention << '\n';
            }
        }
        // The evaluator sees object centres, never supplied to the policy
        // outside its simulated observation range. Clearance is signed
        // point-to-rectangle distance minus the actor's footprint radius.
        for (auto &actor : obs.tracks) {
            double dx = actor.x - p.x, dy = actor.y - p.y;
            double x = dx * std::cos(p.yaw) + dy * std::sin(p.yaw);
            double y = dy * std::cos(p.yaw) - dx * std::sin(p.yaw);
            double gap =
                std::hypot(x - std::clamp(x, -.85, 3.25), y - std::clamp(y, -.9, .9)) - actor.radius;
            result.clearance = std::min(result.clearance, gap);
            if (gap < 0)
                result.collision = true;
        }
        double gap = sc.line - pos.s - 3.25;
        stopped = gap >= 0 && gap <= 2.5 && p.speed < .13 ? stopped + dt : 0;
        longest = std::max(longest, stopped);
        if (sc.type == 2 && gap < 0 && longest < 1.)
            result.rule = true;
        if (sc.type == 3 && t < sc.release && gap < 0)
            result.rule = true;
        if (p.speed > (sc.type == 0 && pos.s + 3.25 >= 10 ? 10. : 30. / 3.6) + .05)
            result.rule = true;
        result.maxOffset = std::max(result.maxOffset, pos.error);
        if (pos.error > .9)
            result.lane = true;
        if (distance({p.x, p.y}, sc.lane.points.back()) < .65 && p.speed < .12) {
            result.arrived = true;
            break;
        }
        // Midpoint bicycle integration at 10 Hz with finite actuator rates.
        steer += std::clamp(action.steer - steer, -dt, dt);
        double v = p.speed + std::clamp(action.speed - p.speed, -5 * dt, 2.5 * dt);
        double ds = (v + p.speed) * .5 * dt, dtheta = ds * std::tan(steer) / 2.4;
        result.distance += ds;
        p.x += ds * std::cos(p.yaw + dtheta * .5);
        p.y += ds * std::sin(p.yaw + dtheta * .5);
        p.yaw += dtheta;
        p.speed = v;
    }
    return result;
}
std::ofstream output(const fs::path &path) {
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path);
    out << std::setprecision(9);
    return out;
}
void train(fs::path file) {
    auto dir = file.parent_path();
    if (!dir.empty())
        fs::create_directories(dir);
    auto csv = output(dir / "demonstrations.csv");
    csv << "source,seed,scenario,frame";
    for (auto name : attributes)
        csv << ',' << name;
    csv << ",expert_mode,expert_speed_mps,proposal,proposal_mps,applied_target_mps,intervention\n";
    Dataset rows;
    int completed = 0;
    for (int i = 100; i < 170; ++i)
        completed += run(Scenario(i), {}, &rows, &csv, "expert").success();
    size_t initial = rows.size();
    auto model = std::make_shared<Forest>();
    model->fit(rows, 107);
    int aggregated = 0;
    // One DAgger round. Roll out the cloned policy with its online supervisor,
    // retain *all* valid visited states and query the original expert.
    for (int i = 200; i < 220; ++i)
        aggregated += run(Scenario(i), model, &rows, &csv, "dagger").success();
    csv.close();
    model->fit(rows, 108);
    model->save(file.string());
    std::array<int, COUNT> counts{};
    for (const auto &row : rows)
        ++counts[row.expert.mode];
    auto out = output(dir / "training.json");
    out << "{\n  \"domain\": \"synthetic observations with bicycle dynamics\",\n"
        << "  \"expert_seeds\": [100,169], \"dagger_seeds\": [200,219],\n"
        << "  \"expert_successes\": " << completed << ", \"dagger_successes\": " << aggregated << ",\n"
        << "  \"expert_samples\": " << initial << ", \"dagger_samples\": " << rows.size() - initial
        << ", \"training_samples\": " << rows.size()
        << ", \"fit_seeds\": [107,108],\n  \"label_counts\": {";
    for (int i = 0; i < COUNT; ++i)
        out << (i ? ", " : "") << '\"' << modes[i] << "\": " << counts[i];
    out << "}\n}\n";
    out.close();
    std::cout << "Recorded " << initial << " expert and " << rows.size() - initial
              << " DAgger samples, trained " << file << '\n';
}
void evaluate(fs::path file, fs::path dir) {
    auto model = std::make_shared<Forest>();
    model->load(file.string());
    fs::create_directories(dir);
    auto csv = output(dir / "episodes.csv");
    csv << "policy,seed,scenario,success,arrived,collision,rule_violation,lane_departure,seconds,"
           "metres,max_offset_m,min_clearance_m,veto_frames,veto_events,frames,agreement,speed_mae_"
           "mps\n";
    auto json = output(dir / "summary.json");
    json << "{\n  \"domain\": \"synthetic observations with bicycle dynamics, no camera or SLAM\",\n"
         << "  \"held_out_seeds\": [3000,3029], \"frequency_hz\": 10, \"timeout_s\": 45,\n"
         << "  \"policies\": {\n";
    for (bool learned : {false, true}) {
        const char *name = learned ? "learned" : "expert";
        int success = 0, arrived = 0, collision = 0, rule = 0, lane = 0, events = 0, veto = 0,
            frames = 0, matched = 0, labels = 0;
        double metres = 0, error = 0, worst = 0, seconds = 0;
        for (int i = 3000; i < 3030; ++i) {
            Scenario s(i);
            auto m = run(s, learned ? model : nullptr);
            success += m.success();
            arrived += m.arrived;
            collision += m.collision;
            rule += m.rule;
            lane += m.lane;
            events += m.events;
            veto += m.veto;
            frames += m.frames;
            metres += m.distance;
            matched += m.matched;
            labels += m.labels;
            error += m.absError;
            worst = std::max(worst, m.maxOffset);
            if (m.success())
                seconds += (m.frames - 1) * dt;
            csv << name << ',' << i << ',' << scenes[s.type] << ',' << m.success() << ',' << m.arrived
                << ',' << m.collision << ',' << m.rule << ',' << m.lane << ',' << (m.frames - 1) * dt
                << ',' << m.distance << ',' << m.maxOffset << ',';
            if (m.clearance < 1e6)
                csv << m.clearance;
            csv << ',' << m.veto << ',' << m.events << ',' << m.frames << ','
                << double(m.matched) / m.labels << ',' << m.absError / m.labels << '\n';
        }
        // Descriptive 95% Wilson interval across episodes, never frames.
        constexpr double z = 1.959963984540054, n = 30;
        double p = success / n, center = (success + .5 * z * z) / (n + z * z);
        double half = z * std::sqrt(n * p * (1. - p) + .25 * z * z) / (n + z * z);
        json << "    \"" << name << "\": {\"episodes\": 30, \"successes\": " << success
             << ", \"success_wilson_95\": [" << std::max(0., center - half) << ", "
             << std::min(1., center + half) << "], \"arrivals\": " << arrived
             << ", \"collisions\": " << collision << ", \"rule_violations\": " << rule
             << ", \"lane_departures\": " << lane << ", \"timeouts\": " << 30 - arrived
             << ", \"metres\": " << metres << ", \"mean_success_seconds\": ";
        if (success)
            json << seconds / success;
        else
            json << "null";
        json << ", \"maximum_offset_m\": " << worst << ", \"intervention_frames\": " << veto
             << ", \"frames\": " << frames << ", \"interventions\": " << events
             << ", \"interventions_per_km\": " << 1000. * events / std::max(.001, metres)
             << ", \"expert_agreement\": " << double(matched) / labels
             << ", \"speed_mae_mps\": " << error / labels << "}" << (learned ? "\n" : ",\n");
        std::cout << name << ": " << success << "/30 successful, " << events
                  << " supervisory interventions\n";
    }
    json << "  }\n}\n";
    json.close();
    csv.close();
}
} // namespace
int main(int argc, char **argv) {
    try {
        if (argc == 3 && std::string(argv[1]) == "train")
            train(argv[2]);
        else if (argc == 4 && std::string(argv[1]) == "evaluate")
            evaluate(argv[2], argv[3]);
        else {
            std::cerr << "Usage: vd_train train MODEL | vd_train evaluate MODEL DIRECTORY\n";
            return 2;
        }
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "vd_train: " << e.what() << '\n';
        return 1;
    }
}
