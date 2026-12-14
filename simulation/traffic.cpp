#include "world.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <random>
#include <stdexcept>

namespace vd {
using namespace std;
// Scoring only. Compare the oriented ego footprint with other road users and barriers.
static bool overlaps(const Pose &rear, const Pose &b, double length, double width) {
    double dx = b.x - rear.x - 1.2 * cos(rear.yaw), dy = b.y - rear.y - 1.2 * sin(rear.yaw);
    for (double t : {rear.yaw, b.yaw})
        for (double a : {t, t + 1.5707963267948966}) {
            double extent = 2.05 * abs(cos(a - rear.yaw)) + .9 * abs(sin(a - rear.yaw)) +
                            length * .5 * abs(cos(a - b.yaw)) + width * .5 * abs(sin(a - b.yaw));
            if (abs(dx * cos(a) + dy * sin(a)) > extent)
                return false;
        }
    return true;
}
bool contact(const Pose &rear, const vector<Actor> &actors, const vector<Prop> &props) {
    for (const auto &a : actors) {
        bool person = a.kind == "person";
        if (overlaps(rear, a.pose, person ? .5 : 4.1, person ? .5 : 1.8))
            return true;
    }
    for (const auto &p : props)
        if (p.kind == "barrier" && overlaps(rear, {p.x, p.y, p.yaw}, p.w, p.d))
            return true;
    return false;
}

void Vehicle::step(double speed, double steer, double dt, bool emergency) {
    if (!isfinite(dt) || dt <= 0 || dt > .25 || !isfinite(speed) || !isfinite(steer))
        throw invalid_argument("Invalid control");
    // Saturated velocity servo with a rate-limited steering rack. Substeps
    // keep the midpoint bicycle integrator stable at the camera clock rate.
    for (int k = 0; k < 10; k++) {
        double h = dt / 10.;
        steering += clamp(clamp(steer, -.52, .52) - steering, -h, h);
        double error = (emergency ? 0. : clamp(speed, -3., 10.)) - pose.speed;
        double limit = error * pose.speed < 0 ? (emergency ? 8. : 5.) : 2.5;
        accel = clamp(error / h, -limit, limit);
        double ds = (pose.speed + .5 * h * accel) * h, dyaw = ds * tan(steering) / 2.4;
        pose.x += ds * cos(pose.yaw + .5 * dyaw);
        pose.y += ds * sin(pose.yaw + .5 * dyaw);
        pose.yaw = remainder(pose.yaw + dyaw, 2 * numbers::pi);
        pose.speed += accel * h;
    }
    pose.z = elevation(pose.x, pose.y);
    pose.pitch =
        atan2(elevation(pose.x + 2.4 * cos(pose.yaw), pose.y + 2.4 * sin(pose.yaw)) - pose.z, 2.4);
}
static Pose sample(const vector<Point> &line, double s, double v) {
    for (size_t i = 0; i < line.size(); i++) {
        Point a = line[i], b = line[(i + 1) % line.size()];
        double d = hypot(b.x - a.x, b.y - a.y);
        if (d > 1e-6 && s <= d) {
            double x = lerp(a.x, b.x, s / d), y = lerp(a.y, b.y, s / d);
            return {x, y, atan2(b.y - a.y, b.x - a.x), v, elevation(x, y), atan2(b.z - a.z, d)};
        }
        s -= d;
    }
    return {line[0].x, line[0].y, 0, v, line[0].z};
}
// A car midway through a turn may see a stopped crossing car within
// the broad yield zone even though the two lanes diverge. Confirm swept
// clearance before releasing that yield. Keep following rules for queues.
static bool clearTurn(const vector<Point> &line, double station, double length, const Pose &other) {
    for (int i = 0; i <= 40; ++i) {
        Pose p = sample(line, fmod(station + .3 * i, length), 0);
        auto extent = [](double angle) { return 2.05 * abs(cos(angle)) + .90 * abs(sin(angle)); };
        bool separated = false;
        for (auto t : {p.yaw, other.yaw}) {
            for (double axis : {t, t + numbers::pi / 2}) {
                double gap = abs((p.x - other.x) * cos(axis) + (p.y - other.y) * sin(axis));
                if (gap > extent(axis - p.yaw) + extent(axis - other.yaw) + .35)
                    separated = true;
            }
        }
        if (!separated)
            return false;
    }
    return true;
}
Traffic::Traffic(const World &world, int seed) {
    for (auto &p : world.props)
        if (p.kind == "signal" || p.kind == "stop" || p.kind == "yield" || p.kind == "barrier")
            controls.push_back(p);
    mt19937 rng(seed);
    crossing = world.walk;
    for (int i = 0; i < world.count; i++) {
        const auto &nodes = world.loops.at(i % world.loops.size());
        Circuit r{};
        for (size_t k = 1; k < nodes.size(); k++) {
            int a = nodes[k - 1], b = nodes[k];
            auto path =
                find_if(world.network.roads.begin(), world.network.roads.end(), [&](const Road &road) {
                    return (road.a == a && road.b == b) || (!road.oneWay && road.a == b && road.b == a);
                });
            if (path == world.network.roads.end())
                throw logic_error("disconnected NPC route");
            auto p = path->points;
            if (path->a != a)
                reverse(p.begin(), p.end());
            // Offset to the right lane and smooth the tangent at joins.
            for (size_t j = 1; j + 1 < p.size(); j++) {
                auto q = p[j];
                double t = atan2(p[j + 1].y - p[j - 1].y, p[j + 1].x - p[j - 1].x);
                r.line.push_back({q.x + 1.8 * sin(t), q.y - 1.8 * cos(t), q.z});
            }
        }
        for (int pass = 0; pass < 2; pass++) {
            auto copy = r.line;
            for (size_t k = 0; k < copy.size(); k++) {
                auto a = copy[(k + copy.size() - 1) % copy.size()], b = copy[k],
                     c = copy[(k + 1) % copy.size()];
                r.line[k] = {(a.x + 2 * b.x + c.x) / 4, (a.y + 2 * b.y + c.y) / 4, b.z};
            }
        }
        for (size_t k = 0; k < r.line.size(); k++) {
            auto a = r.line[k], b = r.line[(k + 1) % r.line.size()];
            r.length += hypot(a.x - b.x, a.y - b.y);
        }
        r.limit = 5.2 + (rng() % 24) / 10.;
        r.s = r.length *
                  array<double, 12>{.24, .94, .28, .51, .67, .39, .76, .134, .07, .85, .35, .72}[i] +
              (rng() % 80) / 10.;
        for (int tries = 0; tries < 50; tries++) {
            auto p = sample(r.line, r.s, r.limit);
            if (hypot(p.x - world.spawn.x, p.y - world.spawn.y) > 16 &&
                none_of(actors.begin(), actors.end(),
                        [&](auto &a) { return hypot(a.pose.x - p.x, a.pose.y - p.y) < 12; }))
                break;
            r.s = fmod(r.s + 14, r.length);
        }
        routes.push_back(r);
        actors.push_back({i, "car", sample(r.line, r.s, r.limit)});
    }
    if (crossing)
        actors.push_back(
            {world.count, "person", {crossing->x, crossing->y, numbers::pi / 2, 0, crossing->z}});
    for (auto p : world.parked)
        actors.push_back({int(actors.size()), "car", p});
}
void Traffic::step(double t, double dt, const Pose &ego) {
    if (crossing) {
        auto &ped = actors.at(routes.size()).pose;
        double phase = fmod(t, 32.);
        ped.y = clamp(phase - 6., 0., 12.) + crossing->y - clamp(phase - 19., 0., 12.);
        ped.yaw = phase < 19 ? numbers::pi / 2 : -numbers::pi / 2;
        ped.speed = (phase > 6 && phase < 18) || (phase > 19 && phase < 31) ? 1 : 0;
        ped.z = elevation(ped.x, ped.y);
    }
    auto previous = actors;
    for (size_t i = 0; i < routes.size(); i++) {
        auto &r = routes[i];
        auto &p = actors[i].pose;
        double target = r.limit;
        auto gap = [&](double x, double y) {
            return pair{(x - p.x) * cos(p.yaw) + (y - p.y) * sin(p.yaw),
                        -(x - p.x) * sin(p.yaw) + (y - p.y) * cos(p.yaw)};
        };
        auto follow = [&](const Pose &q, int id) {
            auto [f, l] = gap(q.x, q.y);
            if (f > 0 && abs(l) < 1.95)
                target = min(target, max(0., (f - 5.2) * .8));
            // Yield to crossing traffic in the junction.
            else if ((id < int(i) || (crossing && id == int(routes.size()))) && f > 0 && f < 11 &&
                     abs(l) < 6 && cos(q.yaw - p.yaw) < .5) {
                if (id >= 0 && id < int(routes.size()) && q.speed < .15 &&
                    clearTurn(r.line, r.s, r.length, q))
                    return;
                target = min(target, max(0., (f - 4) * .75));
            }
        };
        follow(ego, -1);
        for (auto &a : previous)
            if (a.id != int(i))
                follow(a.pose, a.id);
        for (auto &sign : controls) {
            auto [f, l] = gap(sign.x, sign.y);
            if (f < .5 || f > 25)
                continue;
            if (sign.kind == "barrier" && abs(l) < 2) {
                target = min(target, max(0., f - 3));
                continue;
            }
            if (l < -5 || l > -.5 || cos(p.yaw - sign.yaw) < .8)
                continue;
            if (sign.kind == "signal" && string_view(signal(t, sign.yaw)) != "green")
                target = min(target, max(0., (f - 2.5) * 1.4));
            if (sign.kind == "yield")
                target = min(target, 3.);
            if (sign.kind == "stop" && t - r.lastStop > 7) {
                target = min(target, max(0., (f - 2.5) * 1.4));
                if (p.speed < .15 && f < 3.5) {
                    r.lastStop = t;
                    r.stopUntil = t + 1.5;
                }
            }
        }
        if (t < r.stopUntil)
            target = 0;
        double v = p.speed + clamp(target - p.speed, -5 * dt, 2 * dt);
        r.s = fmod(r.s + v * dt, r.length);
        p = sample(r.line, r.s, v);
    }
}
} // namespace vd
