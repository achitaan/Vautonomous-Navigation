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
        if (end && obstacle && !c.occupied) {
            // Unrelated single hits seconds apart do not confirm a surface.
            if (time - c.lastHit > .55 && c.before < 1.4f)
                c.before = 0;
            c.lastHit = time;
            c.occupied = true;
        }
        // Two independent free returns clear even a saturated obstacle.
        c.odds =
            c.occupied ? std::min(4.f, std::max(0.f, c.before) + 1.1f) : std::max(-3.f, c.before - 1.4f);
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
// Longitudinal depth uncertainty grows faster than angular uncertainty.
// Compare centers along the viewing ray and across it independently so that
// two vehicles in parallel lanes do not merge at long range.
struct Residual {
    double along, across, range;
    Residual(const Track &a, const Track &b, const Pose &ego) {
        double x = a.x - ego.x, y = a.y - ego.y;
        range = std::hypot(x, y);
        if (range < 1e-6) {
            x = 1;
            y = 0;
        } else {
            x /= range;
            y /= range;
        }
        along = std::abs((a.x - b.x) * x + (a.y - b.y) * y);
        across = std::abs((a.y - b.y) * x - (a.x - b.x) * y);
    }
    double depthError() const { return std::min(5., .0016 * range * range); }
};

bool duplicate(const Track &a, const Track &b, const Pose &ego) {
    if (a.kind != b.kind)
        return false;
    Residual d(a, b, ego);
    if (a.kind == "car")
        return d.across < 1.50 && d.along < 2.1 + d.depthError();
    if (a.kind == "person")
        return d.across < .42 && d.along < .52;
    return d.across < .7 && d.along < .65;
}
} // namespace

void World::track(Observation &obs, const Detections &detections, const std::vector<double> &visible) {
    const double now = obs.time;
    auto measured = detections.objects;
    std::erase_if(measured, [](auto &m) {
        return !std::isfinite(m.x) || !std::isfinite(m.y) || !(m.confidence > 0);
    });
    std::stable_sort(measured.begin(), measured.end(),
                     [](auto &a, auto &b) { return a.confidence > b.confidence; });
    std::vector<Track> unique;
    for (auto &m : measured)
        if (std::none_of(unique.begin(), unique.end(),
                         [&](auto &u) { return duplicate(u, m, obs.ego); }))
            unique.push_back(m);

    std::erase_if(targets, [&](auto &t) { return now - t.last > (t.state.hits == 1 ? .22 : .70); });
    auto predict = [&](const Target &target) {
        Track t = target.state;
        t.age = now - target.last;
        t.x += t.vx * t.age;
        t.y += t.vy * t.age;
        t.confidence *= std::exp(-2. * t.age);
        return t;
    };
    // Sort all admissible pairs before assigning either endpoint. A weak
    // observation at the edge of an image cannot steal a better center match.
    struct Match {
        double cost;
        size_t target, detection;
    };
    std::vector<Match> matches;
    for (size_t i = 0; i < targets.size(); ++i) {
        Track a = predict(targets[i]);
        for (size_t j = 0; j < unique.size(); ++j) {
            auto &b = unique[j];
            if (a.kind != b.kind || a.age <= 0)
                continue;
            Residual d(a, b, obs.ego);
            double across = a.kind == "car" ? 1.55 + 4 * a.age : .65 + 2.3 * a.age;
            // Contact-height depth changes by about z²/(f*h) per pixel.
            // The auxiliary 320 px cameras have f=160 instead of f=480.
            // Allow that quantization only for association along the ray,
            // never for merging two current observations or crossing lanes.
            double forward =
                (a.x - obs.ego.x) * std::cos(obs.ego.yaw) + (a.y - obs.ego.y) * std::sin(obs.ego.yaw);
            double uncertainty = d.depthError();
            if (forward < .7 * d.range && d.across < 1.15)
                uncertainty = std::min(11., d.range * d.range / (160 * .98));
            double along = a.kind == "car" ? 2.8 + 5 * a.age + uncertainty : 1.35 + 2 * a.age;
            double err = std::hypot(d.across / across, d.along / along);
            if (err < 1)
                matches.push_back({err + .15 * a.age, i, j});
        }
    }
    std::stable_sort(matches.begin(), matches.end(), [](auto &a, auto &b) { return a.cost < b.cost; });
    std::vector<bool> assigned(unique.size());
    for (auto match : matches) {
        auto &target = targets[match.target];
        if (assigned[match.detection] || target.last == now)
            continue;
        assigned[match.detection] = true;
        auto &t = target.state;
        const auto &m = unique[match.detection];
        double dt = now - target.last;
        double beta = t.kind == "car" ? .065 : t.hits < 3 ? .38 : .20;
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
        ++t.hits;
        target.last = now;
        target.clearFrames = 0;
    }
    for (size_t i = 0; i < unique.size(); ++i) {
        if (assigned[i])
            continue;
        Track m = unique[i];
        m.id = nextId++;
        m.hits = 1;
        m.age = 0;
        targets.push_back({m, now});
    }
    // Expire an old prediction that now overlaps a fresh sighting. Leave
    // neighboring distinct measurements alone, even in a tight queue.
    std::erase_if(targets, [&](const Target &t) {
        if (t.last == now)
            return false;
        auto a = predict(t);
        return std::any_of(unique.begin(), unique.end(),
                           [&](auto &b) { return duplicate(a, b, obs.ego); });
    });
    // Retire a missed track early only when two frames positively observe
    // the road beyond most of its footprint. A nearer surface, blank stereo,
    // or an edge of the image supplies no evidence of disappearance.
    const double f = visible.size() * .5;
    const double c = std::cos(obs.ego.yaw), s = std::sin(obs.ego.yaw);
    std::erase_if(targets, [&](Target &t) {
        if (t.last == now)
            return false;
        Track a = predict(t);
        double dx = a.x - obs.ego.x, dy = a.y - obs.ego.y;
        double z = dx * c + dy * s - 2.5;
        if (z < 1 || z > 23) {
            t.clearFrames = 0;
            return false;
        }
        double center = f * (1. - (-dx * s + dy * c - .2) / z);
        int radius = std::max(2, int(f * a.radius * .75 / z));
        int through = 0;
        for (int offset = -radius; offset <= radius; ++offset) {
            int u = std::lround(center) + offset;
            if (u >= 0 && u < int(visible.size()) && visible[u] > z + 2.4)
                ++through;
        }
        t.clearFrames = through > .8 * (2 * radius + 1) ? t.clearFrames + 1 : 0;
        return t.clearFrames >= 2;
    });
    for (auto &t : targets)
        obs.tracks.push_back(predict(t));
}

void World::update(Observation &obs, const StereoFrame &s, const Detections &detections) {
    const double now = obs.time;
    // Paper ablation. Keep the same camera returns, clear only the persistent
    // occupancy evidence, and admit one measured hit in the current frame.
    const char *ablation = std::getenv("VD_NO_MEMORY");
    const bool currentOnly = ablation && std::string_view(ablation) == "1";
    if (currentOnly)
        std::fill(cells.begin(), cells.end(), Cell{});
    std::vector<double> visible(s.w);
    std::vector<Column> columns(s.w);
    for (int u = 1; u < s.w - 1; ++u)
        columns[u] = measureColumn(s, u);
    Point camera = project(obs.ego, 2.5, .2, 1.25);
    std::vector<double> clear;
    for (int u = 2; u < s.w - 2; ++u) {
        double d = columns[u].hit;
        // Require a continuous vertical surface with about 10 cm of
        // physical width. Reject isolated speckle in the near field.
        int half = std::clamp(int(.05 * (s.w / 2.) / std::max(d, 1.)), 1, 7);
        bool wall = d > 0 && u >= half && u + half < s.w;
        for (int k = 1; wall && k <= half; k++)
            wall = std::abs(columns[u - k].hit - d) < .55 && std::abs(columns[u + k].hit - d) < .55;
        double range = wall ? d : columns[u].free;
        if (!range)
            continue; // no return is unknown, never free
        bool dynamic = u < int(detections.movingColumns.size()) && detections.movingColumns[u];
        if (dynamic) {
            // A visible car may sit in front of a farther wall or a valid
            // road disparity. Fuse only the visible interval in front of it.
            double limit = u < int(detections.movingDepth.size()) ? detections.movingDepth[u] : 0;
            if (limit <= 0)
                continue;
            if (wall && d < limit - std::max(1., limit * .18))
                dynamic = false;
            else
                range = std::min(range, std::max(.1, limit - .25));
        }
        double lateral = .20 - (u - s.w / 2.) * range / (s.w / 2.);
        Point end = project(obs.ego, 2.5 + range, lateral);
        if (std::abs(end.x - obs.ego.x) > 29.8 || std::abs(end.y - obs.ego.y) > 29.8)
            continue;
        ray(camera, end, now, wall && !dynamic);
        visible[u] = range;
        if (std::abs(u - s.w / 2.) < s.w * .08)
            clear.push_back(range);
    }
    track(obs, detections, visible);
    if (clear.size() >= 8) {
        std::sort(clear.begin(), clear.end());
        obs.visible = clear[clear.size() * 2 / 3] + 2.5;
    }
    // A confirmed hit requires repeated evidence. Export at most one sample
    // per 30 cm block while preserving the 10 cm occupancy probabilities.
    std::set<std::pair<int, int>> emitted;
    for (auto &c : cells) {
        if (c.odds < (currentOnly ? 1.f : 1.4f) || now - c.lastHit > 4)
            continue;
        if (std::abs(c.x * .1 - obs.ego.x) > 30 || std::abs(c.y * .1 - obs.ego.y) > 30)
            continue;
        if (!emitted.emplace(c.x / 3, c.y / 3).second)
            continue;
        obs.occupied.push_back({(c.x + .5) * .1, (c.y + .5) * .1, obs.ego.z});
    }
}

} // namespace vd::perception
