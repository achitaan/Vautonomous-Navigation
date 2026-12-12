#include "world.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <random>
#include <stdexcept>

namespace vd {
using std::sin, std::cos, std::hypot, std::atan2, std::clamp, std::numbers::pi;
double elevation(double x, double y) {
    // Flat southern terrace, rising wooded slopes in the north.
    double u = clamp((y + 65.) / 170., 0., 1.);
    return u * u * (3 - 2 * u) * (5.8 + 2.9 * sin(.026 * x)) + .85 * sin(.064 * y) * u;
}
static Point pt(double x, double y) {
    return {x, y, elevation(x, y)};
}
static double distance(Point a, Point b) {
    return hypot(a.x - b.x, a.y - b.y);
}
static double roadDistance(Point p, const Network &n) {
    double d = 1e6;
    for (auto &r : n.roads)
        for (auto q : r.points)
            d = std::min(d, distance(p, q));
    return d;
}
World valley(int seed, bool closure) {
    return loadMap("cedar", seed, closure);
}
World loadMap(const std::string &key, int seed, bool closure) {
    World w = layout(key, closure);
    auto mapObjects = std::move(w.props);
    w.props.clear();
    auto [xmin, ymin, xmax, ymax] = w.bounds;
    auto add = [&](std::string kind, double x, double y, double width, double d, double h,
                   double yaw = 0.) {
        w.props.push_back({kind, x, y, elevation(x, y), width, d, h, yaw});
    };
    std::mt19937 rng(seed);
    auto rnd = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    // Built-up farmstead and village, distinct rooflines for stereo matching.
    if (w.theme == "cedar") {
        add("barn", -47, -98, 18, 11, 7.5);
        add("house", -26, -96, 11, 10, 5);
        add("house", -90, -61, 10, 11, 5.2);
        add("barn", -65, -54, 14, 10, 7);
        add("house", 85, -90, 16, 10, 5);
        add("barn", 67, -96, 10, 12, 6);
        for (int j = 0; j < 5; j++)
            for (int side : {-1, 1}) {
                double x = 30 + j * 15;
                add("house", x, 4 + side * (12 + rnd(1, 5)), rnd(8, 11), rnd(7, 11), rnd(4.8, 8),
                    side == 1 ? 0 : pi);
            }
        add("house", -79, -20, 11, 9, 5.8);
        add("house", 73, 101, 11, 8, 5);
    }
    int volume = std::min(2800, std::max(480, (xmax - xmin) * (ymax - ymin) / 180));
    bool regional = w.theme == "cedar" && xmax - xmin > 380;
    for (int i = 0; i < (w.theme == "cedar" ? 820 : 0) + (regional || w.theme == "plain" ? volume : 0);
         i++) {
        bool inner = w.theme == "cedar" && i < 820;
        double x = inner ? rnd(-156, 156) : rnd(xmin + 9, xmax - 9),
               y = inner ? rnd(-149, 144) : rnd(ymin + 9, ymax - 9);
        if (!inner && regional && std::abs(x) < 155 && std::abs(y) < 145)
            continue;
        if ((w.theme == "cedar" && x < -48 && x > -105 && y > 9 && y < 73) ||
            roadDistance(pt(x, y), w.network) < 6.3)
            continue;
        bool inside = false;
        for (auto &p : w.props)
            if (std::abs(p.x - x) < p.w / 2 + 1 && std::abs(p.y - y) < p.d / 2 + 1) {
                inside = true;
                break;
            }
        if (!inner)
            for (auto &p : mapObjects)
                if (std::abs(p.x - x) < p.w / 2 + 2 && std::abs(p.y - y) < p.d / 2 + 2) {
                    inside = true;
                    break;
                }
        if (inside)
            continue;
        double h = rnd(4.4, 14);
        if (i % 9)
            add("pine", x, y, h * .34, h * .34, h, rnd(0, 6));
        else
            add("rock", x, y, h * .45, h * .3, h * .23, rnd(0, 6));
    }
    if (w.theme == "cedar")
        for (int side : {-1, 1}) {
            for (double x = -112; x < -7; x += 4.0)
                add("fence", x, -80 + side * (6.1 + .3 * sin(x / 10)), 3.97, .14, rnd(.9, 1.3));
        }
    for (const auto &r : w.network.roads)
        if (!r.oneWay) {
            for (size_t j = 3; j + 3 < r.points.size(); j += 4) {
                auto a = r.points[j], b = r.points[j + 1];
                double yaw = atan2(b.y - a.y, b.x - a.x);
                for (int side : {-1, 1})
                    add("post", a.x - side * 4.32 * sin(yaw), a.y + side * 4.32 * cos(yaw), .18, .18,
                        rnd(.88, 1.28), yaw);
            }
        }
    w.props.insert(w.props.end(), mapObjects.begin(), mapObjects.end());
    return w;
}
const char *signal(double time, double yaw) {
    double s = std::fmod(time + (std::abs(sin(yaw)) > .7 ? 12. : 0.), 24.);
    return s < 10 ? "green" : s < 12 ? "yellow" : "red";
}

void points(std::ostream &o, const std::vector<Point> &ps) {
    o << '[';
    bool sep = false;
    for (auto p : ps) {
        if (sep)
            o << ',';
        sep = true;
        o << '[' << p.x << ',' << p.y << ',' << p.z << ']';
    }
    o << ']';
}
void writeWorld(std::ostream &o, const World &w) {
    const auto &p = w.spawn;
    auto [a, b, c, d] = w.bounds;
    o << std::setprecision(8) << "{\"name\":" << std::quoted(w.name)
      << ",\"theme\":" << std::quoted(w.theme) << ",\"spawn\":[" << p.x << "," << p.y << "," << p.yaw
      << "," << p.z << "],\"bounds\":[" << a << "," << b << "," << c << "," << d << "],\"nodes\":";
    points(o, w.network.nodes);
    o << ",\"roads\":[";
    bool sep = false;
    for (auto &r : w.network.roads) {
        if (sep)
            o << ',';
        sep = true;
        o << "{\"a\":" << r.a << ",\"b\":" << r.b << ",\"oneWay\":" << (r.oneWay ? "true" : "false")
          << ",\"points\":";
        points(o, r.points);
        o << '}';
    }
    o << "],\"destinations\":[";
    sep = false;
    for (auto &d : w.network.destinations) {
        if (sep)
            o << ',';
        sep = true;
        o << "{\"name\":" << std::quoted(d.name) << ",\"point\":[" << d.point.x << ',' << d.point.y
          << ',' << d.point.z << "]}";
    }
    o << "],\"props\":[";
    sep = false;
    for (auto &p : w.props) {
        if (sep)
            o << ',';
        sep = true;
        o << "{\"kind\":\"" << p.kind << "\",\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.z
          << ",\"w\":" << p.w << ",\"d\":" << p.d << ",\"h\":" << p.h << ",\"yaw\":" << p.yaw << '}';
    }
    o << "]}\n";
}
} // namespace vd
