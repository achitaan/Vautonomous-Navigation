#include "core/perception/model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <set>
#include <string_view>

namespace vd::perception {

Point project(const Pose &p, double forward, double left, double up) {
    double horizontal = forward * std::cos(p.pitch) - up * std::sin(p.pitch);
    return {p.x + horizontal * std::cos(p.yaw) - left * std::sin(p.yaw),
            p.y + horizontal * std::sin(p.yaw) + left * std::cos(p.yaw),
            p.z + up * std::cos(p.pitch) + forward * std::sin(p.pitch)};
}

Pose localize(const Pose &origin, const std::array<double, 16> &T) {
    // SharedSlam maps current optical coordinates to the initial left camera.
    // Optical axes right/down/forward. The camera's lever arm must rotate too.
    double x = T[3] + .2 * T[0] + 1.25 * T[1] - 2.5 * T[2];
    double y = T[7] + .2 * T[4] + 1.25 * T[5] - 2.5 * T[6];
    double z = T[11] + .2 * T[8] + 1.25 * T[9] - 2.5 * T[10];
    Point p = project(origin, 2.5 + z, .2 - x, 1.25 - y);
    Point f = project(origin, T[10], -T[2], -T[6]);
    return {p.x, p.y, std::atan2(f.y - origin.y, f.x - origin.x),
            0,   p.z, std::asin(std::clamp(f.z - origin.z, -1., 1.))};
}

World::Cell &World::cell(int x, int y) {
    // World indices tag every slot of the rolling grid. Negative coordinates
    // and traversing more than one grid width cannot alias old observations.
    auto wrap = [](int n) { return (n % size + size) % size; };
    Cell &c = cells[wrap(x) + size * wrap(y)];
    if (c.x != x || c.y != y)
        c = Cell{x, y};
    return c;
}

void World::ray(Point a, Point b, double time, bool obstacle) {
    // A single independent observation per cell and exposure. An occupied
    // endpoint takes precedence over a neighboring beam crossing the cell.
    int x = std::floor(a.x * 10), y = std::floor(a.y * 10);
    int x1 = std::floor(b.x * 10), y1 = std::floor(b.y * 10);
    int dx = std::abs(x1 - x), dy = -std::abs(y1 - y), sx = x < x1 ? 1 : -1, sy = y < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        bool end = x == x1 && y == y1;
        auto &c = cell(x, y);
        if (time != c.seen) {
            c.before = time - c.seen > 4 ? 0 : c.odds;
            c.occupied = false;
            c.seen = time;
        }
        if (end && obstacle)
            c.occupied = true;
        c.odds =
            c.occupied ? std::min(4.f, std::max(0.f, c.before) + 1.1f) : std::max(-3.f, c.before - .8f);
        if (end)
            return;
        int twice = 2 * err;
        if (twice >= dy) {
            err += dy;
            x += sx;
        }
        if (twice <= dx) {
            err += dx;
            y += sy;
        }
    }
}

namespace {
struct Column {
    double free = 0, hit = 0;
};

Column measureColumn(const StereoFrame &s, int u) {
    const double focal = s.w / 2.;
    Column out;
    // A vertical obstacle projects to a run at roughly constant disparity.
    // Sloped ground follows a disparity gradient. Require finite horizontal
    // support, physical height and several vertically separated samples.
    int top = 0, count = 0;
    double sum = 0;
    for (int v = s.h / 4; v < s.h; ++v) {
        int idx = v * s.w + u;
        double d = s.disparity[idx];
        if (d < .4 * focal / 28 || d >= 96 || !std::isfinite(d) ||
            (std::abs(d - s.disparity[idx - 1]) > 1 && std::abs(d - s.disparity[idx + 1]) > 1)) {
            count = 0;
            continue;
        }
        double z = .4 * focal / d;
        double h = 1.25 - (v - s.h * .5) * z / focal;
        if (std::abs(h) < .24 && v > s.h / 2)
            out.free = std::max(out.free, z);
        if (h < .12 || h > 2.6) {
            count = 0;
            continue;
        }
        if (!count || std::abs(sum / count - d) > std::max(.75, .07 * d)) {
            top = v;
            sum = 0;
            count = 0;
        }
        ++count;
        sum += d;
        if (count >= 5 && (v - top) * z / focal > .43 && h < .9) {
            double range = .4 * focal * count / sum;
            out.hit = out.hit ? std::min(range, out.hit) : range;
        }
    }
    return out;
}
} // namespace

void World::update(Observation &obs, const StereoFrame &s, const Detections &detections) {
    const double now = obs.time;
    // Paper ablation. Keep the same camera returns, clear only the persistent
    // occupancy evidence, and admit one measured hit in the current frame.
    const char *ablation = std::getenv("VD_NO_MEMORY");
    const bool currentOnly = ablation && std::string_view(ablation) == "1";
    if (currentOnly)
        std::fill(cells.begin(), cells.end(), Cell{});
    // Associate observations to predicted centers. No actor IDs cross the
    // camera boundary. One measurement per track per exposure.
    std::erase_if(targets, [&](auto &t) { return now - t.last > .7; });
    for (const auto &m : detections.objects) {
        Target *best = nullptr;
        double gate = m.kind == "car" ? 3.6 : 1.4;
        for (auto &t : targets) {
            const auto &a = t.state;
            if (a.kind != m.kind || t.last == now)
                continue;
            double dt = now - t.last;
            double err = std::hypot(a.x + a.vx * dt - m.x, a.y + a.vy * dt - m.y);
            if (err < gate) {
                gate = err;
                best = &t;
            }
        }
        if (!best) {
            targets.push_back({m, now, 1});
            targets.back().state.id = nextId++;
            continue;
        }
        auto &t = best->state;
        double dt = now - best->last;
        // Suppress range quantization in the velocity estimate, especially
        // for cars subtending just a few pixels. The predicted position still
        // responds to new measurements every exposure.
        double beta = t.kind == "car" ? .065 : best->hits < 3 ? .38 : .20;
        double limit = t.kind == "person" ? 3.5 : t.kind == "barrier" ? 0 : 16;
        auto correct = [&](double &p, double &v, double measurement) {
            p += v * dt;
            double err = measurement - p;
            p += (t.kind == "car" ? .46 : .70) * err;
            v = std::clamp(v + beta * err / dt, -limit, limit);
        };
        correct(t.x, t.vx, m.x);
        correct(t.y, t.vy, m.y);
        t.confidence = std::min(1., .6 * t.confidence + .5 * m.confidence);
        ++best->hits;
        best->last = now;
    }
    for (const auto &a : targets) {
        Track pred = a.state;
        double dt = now - a.last;
        pred.x += pred.vx * dt;
        pred.y += pred.vy * dt;
        pred.confidence *= std::exp(-dt * 2.);
        obs.tracks.push_back(pred);
    }

    std::vector<Column> columns(s.w);
    for (int u = 1; u < s.w - 1; ++u)
        columns[u] = measureColumn(s, u);
    Point camera = project(obs.ego, 2.5, .2, 1.25);
    std::vector<double> clear;
    for (int u = 2; u < s.w - 2; ++u) {
        double d = columns[u].hit;
        bool wall =
            d && std::abs(columns[u - 1].hit - d) < .55 && std::abs(columns[u + 1].hit - d) < .55;
        double range = wall ? d : columns[u].free;
        if (!range)
            continue; // no return is unknown, never free
        double lateral = .20 - (u - s.w / 2.) * range / (s.w / 2.);
        Point end = project(obs.ego, 2.5 + range, lateral);
        bool dynamic = !detections.movingColumns.empty() && detections.movingColumns[u];
        ray(camera, end, now, wall && !dynamic);
        if (std::abs(u - s.w / 2.) < s.w * .08)
            clear.push_back(range);
    }
    if (clear.size() >= 8) {
        std::sort(clear.begin(), clear.end());
        obs.visible = clear[clear.size() * 2 / 3] + 2.5;
    }
    // A confirmed hit requires repeated evidence. Export at most one sample
    // per 30 cm block while preserving the 10 cm occupancy probabilities.
    std::set<std::pair<int, int>> emitted;
    for (auto &c : cells) {
        if (c.odds < (currentOnly ? 1.f : 1.4f) || now - c.seen > 4)
            continue;
        if (std::abs(c.x * .1 - obs.ego.x) > 30 || std::abs(c.y * .1 - obs.ego.y) > 30)
            continue;
        if (!emitted.emplace(c.x / 3, c.y / 3).second)
            continue;
        obs.occupied.push_back({(c.x + .5) * .1, (c.y + .5) * .1, obs.ego.z});
    }
}

} // namespace vd::perception
