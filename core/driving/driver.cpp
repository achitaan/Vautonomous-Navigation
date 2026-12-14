#include "driver.hpp"
#include "route.hpp"
#include <algorithm>
#include <cstdlib>
#include <map>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace vd {
using namespace driving;
namespace {
constexpr double front = 3.25, horizon = 60., hold = 1.5;
constexpr double memorySeconds = .6;
constexpr double defaultLimit = 30. / 3.6;
bool finitePose(Pose p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw) && std::isfinite(p.speed) &&
           p.speed >= -.5 && p.speed < 50;
}
struct Inputs {
    double speed = 0, limit = defaultLimit, curve = 0, visible = 0, goal = horizon, lead = horizon,
           leadSpeed = 0, conflict = horizon, eta = 10, red = horizon, stop = horizon, yield = horizon,
           blocked = horizon, held = 0, junction = horizon, uncertain = 0, offset = 0, confidence = 1;
    Features values() const {
        return {float(speed),     float(limit),     float(curve),     float(visible), float(goal),
                float(lead),      float(leadSpeed), float(conflict),  float(eta),     float(red),
                float(stop),      float(yield),     float(blocked),   float(held),    float(junction),
                float(uncertain), float(offset),    float(confidence)};
    }
};
double brake(double free, double a) {
    return std::sqrt(2 * a * std::max(0., free));
}
Decision expert(const Inputs &f) {
    Decision d{CRUISE, std::min(8., f.limit * .96)};
    auto cap = [&](Mode mode, double v) {
        if (v < d.speed) {
            d.speed = std::max(0., v);
            d.mode = mode;
        }
    };
    cap(CAUTION, std::sqrt(2. / std::max(.001, f.curve)));
    cap(CAUTION, brake(f.visible - front - 1., 2.));
    if (f.junction < 12)
        cap(CAUTION, 4.2);
    if (f.yield < 14)
        cap(YIELD, 2.8);
    if (f.lead < horizon)
        cap(FOLLOW, std::max(0., .6 * (f.lead - 2) + .5 * f.leadSpeed));
    if (f.conflict < horizon)
        cap(YIELD, brake(f.conflict - 2., 2.4));
    if (f.blocked < horizon)
        cap(STOP, brake(f.blocked - 1.2, 2.5));
    if (f.red < horizon || f.stop < horizon)
        cap(STOP, brake(std::min(f.red, f.stop) - .9, 2.3));
    cap(ARRIVE, brake(f.goal - .24, 2.1));
    if (d.speed < .1) {
        d.speed = 0;
        if (d.mode != ARRIVE)
            d.mode = WAIT;
    }
    return d;
}
// Independent limits, not a second driver. Only reduce an unsafe proposal.
void supervise(Action &a, const Inputs &f) {
    auto cap = [&](double speed, const char *why) {
        if (speed + 1e-5 < a.speed) {
            a.speed = std::max(0., speed);
            a.intervention = true;
            a.reason = why;
        }
    };
    cap(std::min(f.limit, 10.), "speed limit");
    cap(std::sqrt(3. / std::max(.001, f.curve)), "corner speed");
    cap(brake(f.visible - front - .6 - .15 * f.speed, 4.), "sight distance");
    if (f.lead < horizon)
        cap(brake(f.lead - 1.1 - .25 * f.speed, 3.5), "lead clearance");
    if (f.conflict < horizon)
        cap(brake(f.conflict - 1.5 - .2 * f.speed, 3.6), "crossing traffic");
    if (f.blocked < horizon)
        cap(brake(f.blocked - .7 - .2 * f.speed, 4.), "occupied corridor");
    if (f.red < horizon || f.stop < horizon)
        cap(brake(std::min(f.red, f.stop) - .55 - .15 * f.speed, 3.8), "stop line");
    cap(brake(f.goal - .18 - .1 * f.speed, 3.), "destination");
    if (f.confidence < .45)
        cap(1.8, "tracking confidence");
    if (f.offset > 2.)
        cap(1., "lane recovery");
}
bool signal(const std::string &kind) {
    return kind == "red" || kind == "yellow" || kind == "green";
}
struct Control {
    std::string kind;
    double s, seen, held = 0;
};
struct TimedTrack {
    Track track;
    double stamp;
};
} // namespace
struct Driver::State {
    std::optional<Point> target;
    Route route;
    Inputs latestInputs;
    double s = 0, steer = 0, limit = defaultLimit, shift = 0, lateralStart = 0;
    std::optional<double> last;
    double replanAfter = 0;
    bool newGoal = false;
    const bool prediction = [] {
        const char *flag = std::getenv("VD_NO_PREDICTION");
        return !flag || std::string_view(flag) != "1";
    }();
    std::vector<Control> controls;
    std::map<int, TimedTrack> actors;
    // Sparse rolling 10 cm occupancy. Unknown cells are not cleared by a
    // missing disparity. Time and range bound memory of old measurements.
    std::map<std::pair<int, int>, double> cells;

    void follow(Route next) {
        // Keep still-relevant signals, including a temporarily occluded red
        // light, only if the new route approaches them in the same direction.
        for (auto &c : controls) {
            auto p = next.project(route.at(c.s));
            double heading = angle(route.at(c.s - .5), route.at(c.s + .5));
            c.s = p.error < 2 && std::cos(p.yaw - heading) > .7 ? p.s : -10;
        }
        std::erase_if(controls, [](auto &c) { return c.s < 0; });
        route = std::move(next);
        s = shift = lateralStart = 0;
    }
    bool detour(const Network &roads, const Observation &o) {
        if (o.time < replanAfter || route.points.empty())
            return false;
        // Only reject a directed link after repeated barrier detections.
        // Require space to change route before the turn. Already committed
        // cars stop in lane rather than making an unverified U-turn.
        for (auto &t : o.tracks) {
            if (t.kind != "barrier" || !(t.confidence >= .65) || t.age != 0)
                continue;
            auto prev = actors.find(t.id);
            Point hit{t.x, t.y};
            if (prev == actors.end())
                continue;
            // A coasting track is not another visual detection. Check the
            // original sighting time before motion() refreshes this frame.
            const auto &old = prev->second.track;
            double age = o.time - prev->second.stamp + old.age;
            if (old.kind != "barrier" || !(age > 0 && age <= memorySeconds) ||
                (t.hits > 0 && t.hits <= old.hits) || !(distance(hit, {old.x, old.y}) <= 2.))
                continue;
            auto q = route.project(hit, s, s + 45.);
            if (q.error >= 1.2 || std::none_of(route.junctions.begin(), route.junctions.end(),
                                               [&](double j) { return j > s + 9 && j < q.s - 5; }))
                continue;
            replanAfter = o.time + 2.;
            Route alternate = plan(roads, o.ego, *target, &hit);
            if (alternate.points.empty() ||
                distance(alternate.points.back(), route.points.back()) > 2.5 ||
                alternate.project(hit).error < 1.5)
                continue;
            follow(std::move(alternate));
            return true;
        }
        return false;
    }
    void signals(const Observation &o, Inputs &f, double dt) {
        for (auto &sign : o.signs) {
            if (!(sign.confidence >= .5) || !std::isfinite(sign.x) || !std::isfinite(sign.y))
                continue;
            auto p = route.project({sign.x, sign.y}, s - 3, s + horizon);
            if (p.error > 6 || p.offset > 1.1 || p.s < s - 1)
                continue;
            // At 40 m the 0.34 m lens spans only four pixels. More distant
            // range outliers can create a duplicate stale signal at the same
            // junction. This still leaves 40 m for braking at up to 10 m/s.
            // At long range a partially resolved stop octagon produced
            // several phantom stop lines on the same approach. At 28 m
            // there is still >24 m of bumper clearance for braking.
            if (sign.kind == "stop" && p.s - s > 28.)
                continue;
            if (signal(sign.kind) && p.s - s > 40.)
                continue;
            auto old = std::find_if(controls.begin(), controls.end(), [&](auto &c) {
                return std::abs(p.s - c.s) < 4 &&
                       (c.kind == sign.kind || (signal(c.kind) && signal(sign.kind)));
            });
            if (old == controls.end())
                controls.push_back({sign.kind, p.s, o.time});
            else {
                old->kind = sign.kind;
                old->s = .8 * old->s + .2 * p.s;
                old->seen = o.time;
            }
        }
        for (auto &c : controls) {
            double gap = c.s - s - front;
            if (c.kind == "speed30" || c.kind == "speed40") {
                if (gap <= 0)
                    limit = (c.kind == "speed30" ? 30. : 40.) / 3.6;
                else if (c.kind == "speed30" && gap < 12)
                    f.limit = std::min(f.limit, defaultLimit);
            } else if (c.kind == "stop" && gap > -1.) {
                if (c.held < hold && gap <= 2.4)
                    c.held = f.speed < .13 ? c.held + dt : 0;
                if (c.held < hold)
                    f.stop = std::min(f.stop, gap);
                if (gap < 10)
                    f.held = std::min(hold, c.held);
            } else if (c.kind == "yield" && gap > -3.)
                f.yield = std::min(f.yield, gap);
            else if (signal(c.kind) && gap > -.6) {
                // Hold the front bumper ~4.6 m before the mast to keep the
                // camera's green lamp in frame. An already committed car
                // clears the junction if a green lamp leaves the image.
                bool stale = o.time - c.seen > 1.2 && gap > 3.7;
                if (c.kind != "green" || stale)
                    f.red = std::min(f.red, gap - 3.7);
                if (stale)
                    f.uncertain = 1;
            }
        }
        std::erase_if(controls, [&](auto &c) { return c.s < s - 2; });
        f.limit = std::min(f.limit, limit);
    }

    struct StaticHit {
        double station, offset, radius;
    };
    double profile(double distance, double target) const {
        double t = std::clamp(distance / 9., 0., 1.);
        return target * t * t * (3 - 2 * t);
    }
    Point preview(double station) const {
        auto p = route.at(station);
        double yaw = angle(route.at(station - .3), route.at(station + .3));
        double end = std::clamp((route.length() - station) / 8., 0., 1.);
        return advance(p, yaw + std::acos(-1.) * .5,
                       (lateralStart + profile(station - s, shift - lateralStart)) * end);
    }
    void candidates(const std::vector<StaticHit> &hits, double current, Inputs &f, Audit &audit) {
        // A 3.6 m lane leaves 0.9 m on each side of the body. Limit the
        // centre shift to 0.60 m and reserve room for lateral tracking error.
        // No permission to enter an opposing lane is inferred from an empty
        // track list. Moving traffic and junctions suppress new excursions.
        bool constrained =
            f.junction < 17 || f.curve > .045 || f.goal < 14 ||
            std::any_of(
                actors.begin(), actors.end(), [](auto &a) { return a.second.track.kind != "barrier"; });
        double best = -1e9, choice = 0;
        audit.candidates.reserve(5);
        for (double offset : {0., .35, -.35, .60, -.60}) {
            if (constrained && offset != 0) {
                audit.candidates.push_back({offset, 0, 0, false});
                continue;
            }
            double free = horizon;
            for (auto hit : hits) {
                // Test both the front and rear of the vehicle as it sweeps
                // past a cell. Do not assume a lateral jump at close range.
                double lo = current + profile(hit.station - front, offset - current);
                double hi = current + profile(hit.station + .85, offset - current);
                double closest = std::clamp(hit.offset, std::min(lo, hi), std::max(lo, hi));
                if (std::abs(hit.offset - closest) < 1.08 + hit.radius)
                    free = std::min(free, hit.station - front - hit.radius);
            }
            double score = std::min(free, 24.) - 2 * std::abs(offset) - .8 * std::abs(offset - shift);
            audit.candidates.push_back({offset, free, score, true});
            if (score > best) {
                best = score;
                choice = offset;
                f.blocked = free;
            }
        }
        shift = choice;
        lateralStart = shift != 0 ? std::clamp(current, -.60, .60) : 0;
    }

    void motion(const Observation &o, Inputs &f, double lateralPosition, Audit &audit) {
        std::vector<StaticHit> hits;
        for (auto &t : o.tracks) {
            if (!(t.confidence >= .35) || !std::isfinite(t.x) || !std::isfinite(t.y) ||
                !std::isfinite(t.vx) || !std::isfinite(t.vy) || !(t.radius > 0 && t.radius < 8))
                continue;
            actors[t.id] = {t, o.time};
        }
        // A close, repeatedly confirmed car can span the blind area between
        // the front and side images during a turn. Allow a longer handover
        // for these nearly stationary vehicles, without coasting on noisy
        // velocity for the whole interval. One-off detections still expire.
        auto nearStopped = [&](const Track &t) {
            return t.kind == "car" && t.hits >= 8 && std::hypot(t.vx, t.vy) < .8 &&
                   std::hypot(t.x - o.ego.x, t.y - o.ego.y) < 10;
        };
        std::erase_if(actors, [&](auto &it) {
            auto &a = it.second;
            return o.time - a.stamp > (nearStopped(a.track) ? 2.5 : memorySeconds);
        });
        for (auto &[id, a] : actors) {
            auto &t = a.track;
            double age = o.time - a.stamp;
            if (age > memorySeconds && nearStopped(t)) {
                auto held = route.project({t.x, t.y}, s - 2, s + 12);
                if (held.s >= s && held.error <= 1.25 + t.radius) {
                    f.conflict = std::min(f.conflict, held.s - s - front - t.radius);
                    f.eta = 0;
                }
                continue;
            }
            Point p{t.x + age * t.vx, t.y + age * t.vy};
            auto q = route.project(p, s - 4, s + 45);
            double v = t.vx * std::cos(q.yaw) + t.vy * std::sin(q.yaw);
            double lateral = t.vy * std::cos(q.yaw) - t.vx * std::sin(q.yaw);
            double gap = q.s - s - front - t.radius;
            if (q.s >= s && q.error <= 1. + t.radius && std::abs(lateral) < .5 && t.kind == "car" &&
                v >= -.3) {
                if (gap < f.lead) {
                    f.lead = gap;
                    f.leadSpeed = std::max(v, 0.);
                }
                continue;
            }
            if (t.kind == "barrier") {
                if (q.s >= s && q.error < 2. + t.radius)
                    hits.push_back({q.s - s, q.offset, t.radius});
                continue;
            }
            // Sweep constant-velocity predictions against the lane over 5 s.
            // Occupancy at the current position is always considered.
            for (int i = 0; i <= (prediction ? 20 : 0); ++i) {
                double dt = i * .25;
                auto future = route.project({p.x + dt * t.vx, p.y + dt * t.vy}, s - 2, s + 45);
                if (future.s < s || future.error > 1.25 + t.radius)
                    continue;
                double d = future.s - s - front - t.radius;
                if (i > 0 && d > std::max(3., f.speed) * (dt + 2) + 2)
                    continue;
                // Avoid reacting to an adjacent car whose predicted lane
                // entry is behind the ego rear even at 80% of current speed.
                // Keep every current overlap and all pedestrian hypotheses.
                if (i > 0 && t.kind == "car" && future.s + t.radius + 1.35 < s + .8 * f.speed * dt)
                    continue;
                if (d < f.conflict) {
                    f.conflict = d;
                    f.eta = dt;
                }
                break;
            }
        }
        for (auto &p : o.occupied) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || std::abs(p.x) > 1e6 ||
                std::abs(p.y) > 1e6 || distance(p, {o.ego.x, o.ego.y}) > 40)
                continue;
            cells[{int(std::floor(p.x * 10)), int(std::floor(p.y * 10))}] = o.time;
        }
        std::erase_if(cells, [&](auto &item) { return o.time - item.second > memorySeconds; });
        for (auto &[cell, stamp] : cells) {
            Point p{(cell.first + .5) / 10., (cell.second + .5) / 10.};
            auto q = route.project(p, s, s + 30);
            if (q.s >= s && q.error < 1.85)
                hits.push_back({q.s - s, q.offset, 0});
        }
        candidates(hits, lateralPosition, f, audit);
    }
};
Driver::Driver(const Network &roads, const std::string &weights)
    : state(std::make_unique<State>()), roads(roads) {
    if (!weights.empty()) {
        auto model = std::make_shared<Forest>();
        model->load(weights);
        policy = model;
    }
}
Driver::Driver(const Network &roads, std::shared_ptr<const Forest> forest)
    : state(std::make_unique<State>()), roads(roads), policy(std::move(forest)) {
}
Driver::~Driver() = default;
void Driver::reset() {
    state = std::make_unique<State>();
    label = {};
    raw = {};
    trace = {};
}
void Driver::goal(Point p) {
    trace = {};
    state->target = p;
    state->newGoal = true;
}
std::vector<Point> Driver::occupied() const {
    std::vector<Point> points;
    for (auto &[cell, t] : state->cells)
        points.push_back({(cell.first + .5) / 10., (cell.second + .5) / 10.});
    return points;
}
double Driver::speedCeiling() const {
    const auto &f = state->latestInputs;
    if (!trace.planned || f.goal < .35)
        return 0;
    Action a;
    a.speed = state->shift == 0 ? 10. : 3.5;
    supervise(a, f);
    return a.speed;
}
SteeringInput Driver::steeringInput(const Observation &o) const {
    const auto &w = *state;
    if (!trace.planned || !o.valid || !finitePose(o.ego))
        return {};
    const auto &r = w.route;
    auto here = r.project({o.ego.x, o.ego.y}, w.s - 3, w.s + 12);
    auto unit = [](double v) { return float(std::clamp(v, -1., 1.)); };
    auto lateral = [&](double ahead) {
        double station = w.s + ahead;
        auto target = w.preview(std::min(station, r.length()));
        if (station > r.length())
            target = advance(target, angle(r.at(r.length() - 1.), r.points.back()),
                             station - r.length());
        return unit(((target.y - o.ego.y) * std::cos(o.ego.yaw) -
                     (target.x - o.ego.x) * std::sin(o.ego.yaw)) / ahead);
    };
    return {unit(-here.offset / 2.), unit(wrap(here.yaw - o.ego.yaw)),
            lateral(3), lateral(6), lateral(12), unit(o.ego.speed / 10.), unit(o.confidence)};
}

Action Driver::step(const Observation &o) {
    Action a;
    auto &w = *state;
    label = {};
    raw = {};
    trace = {};
    auto halt = [&](std::string reason, bool veto = true) {
        a.speed = 0;
        a.steer = 0;
        a.intervention = veto;
        a.reason = reason;
        a.mode = "STOP";
        return a;
    };
    if (!w.target)
        return halt("no goal", false);
    if (!o.valid || !finitePose(o.ego) || !(o.confidence >= .2) || !std::isfinite(o.time) ||
        !std::isfinite(o.visible) || o.visible <= 0)
        return halt("invalid camera observation");
    double dt = w.last ? o.time - *w.last : .1;
    // A destination change while paused can reuse the most recent image
    // exactly once, without aging stop timers or moving the steering rack.
    if (dt < 0 || (dt == 0 && !w.newGoal))
        return halt("stale camera observation");
    w.last = o.time;
    if (dt > .5)
        return halt("camera update timeout");
    if (w.newGoal || w.route.points.empty()) {
        w.follow(plan(roads, o.ego, *w.target));
        w.newGoal = false;
    }
    trace.detoured = w.detour(roads, o);
    auto &r = w.route;
    if (r.points.empty())
        return halt("no reachable lane");
    a.path = r.points;
    if (r.length() < .35)
        return halt("at destination", false);
    auto here = r.project({o.ego.x, o.ego.y}, w.s - 3, w.s + 12);
    if (here.error > 4.5)
        return halt("off route");
    w.s = std::max(w.s, here.s);
    Inputs f;
    f.speed = std::max(0., o.ego.speed);
    f.confidence = std::clamp(o.confidence, 0., 1.);
    f.limit = 10;
    f.visible = std::clamp(o.visible, 0., horizon);
    f.goal = std::min(horizon, r.length() - w.s);
    f.offset = here.error;
    for (double s : r.junctions)
        if (s > w.s - 3)
            f.junction = std::min(f.junction, std::max(0., s - w.s));
    for (double s = w.s; s < std::min(r.length() - 2., w.s + 14); s += .75) {
        auto p = r.at(s), q = r.at(s + 1), b = r.at(s + 2);
        f.curve = std::max(f.curve, std::abs(wrap(angle(q, b) - angle(p, q))));
    }
    w.signals(o, f, dt);
    w.motion(o, f, here.offset, trace);
    trace.planned = true;
    trace.station = w.s;
    trace.length = r.length();
    trace.shift = w.shift;
    trace.rememberedCells = static_cast<int>(w.cells.size());
    trace.rememberedTracks = static_cast<int>(w.actors.size());
    w.latestInputs = f;
    label = {f.values(), expert(f)};
    raw = policy ? policy->predict(label.x, trace.votes, trace.winningSplits) : label.expert;
    a.speed = raw.speed;
    a.mode = modes[raw.mode];
    a.confidence = raw.confidence;
    a.reason = policy ? "imitation" : "expert";
    if (raw.mode == WAIT)
        a.speed = 0;
    supervise(a, f);
    if (w.shift != 0)
        a.speed = std::min(a.speed, 3.5);
    if (f.goal < .35) {
        a.mode = "ARRIVE";
        a.speed = 0;
        a.reason = "at destination";
    }
    // A longer preview damps straight-road weaving at speed. Shorten it in
    // bends to stay on the connector. The displayed target remains on route.
    double look = std::clamp(3. + .58 * f.speed - 8 * f.curve, 2.8, 7.8);
    Point target = w.preview(std::min(w.s + look, r.length())), ego{o.ego.x, o.ego.y, o.ego.z};
    trace.look = look;
    trace.target = target;
    // As the target approaches the rear axle, pure pursuit would divide a
    // small pose error by a vanishing squared distance. Continue the final
    // tangent for lateral control only. The original stop station still wins.
    if (f.goal < look) {
        double yaw = angle(r.at(std::max(0., r.length() - 1.)), r.points.back());
        target = advance(target, yaw, look - f.goal);
    }
    double lateral = (target.y - ego.y) * std::cos(o.ego.yaw) - (target.x - ego.x) * std::sin(o.ego.yaw);
    double range = std::max(look * .8, distance(ego, target));
    double cmd = f.goal < .35 ? 0 : std::atan2(4.8 * lateral, range * range);
    w.steer = std::clamp(std::clamp(cmd, -.52, .52), w.steer - dt, w.steer + dt);
    a.steer = w.steer;
    for (double s = w.s; s < r.length() && s < w.s + 20; s += .5)
        a.plan.push_back(w.preview(s));
    a.plan.push_back(w.preview(std::min(w.s + 20, r.length())));
    return a;
}
} // namespace vd
