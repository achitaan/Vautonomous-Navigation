#include "world.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string_view>
using namespace std;
namespace vd {
namespace {
Point pt(double x, double y) {
    return {x, y, elevation(x, y)};
}

void link(Network &n, int a, int b, double bend, bool oneWay) {
    auto p = n.nodes.at(a), q = n.nodes.at(b);
    double dx = q.x - p.x, dy = q.y - p.y, l = hypot(dx, dy);
    if (l < 6 || l > 2500 || abs(bend) > l / 2)
        throw invalid_argument("invalid road length or bend");
    Road r{a, b, {}, oneWay};
    int count = int(ceil(l / 3));
    for (int i = 0; i <= count; i++) {
        double u = double(i) / count, shift = bend * pow(sin(numbers::pi * u), 2);
        r.points.push_back(pt(p.x + dx * u - dy / l * shift, p.y + dy * u + dx / l * shift));
    }
    n.roads.push_back(r);
}

void readMap(World &w, const string &key, bool closure, int depth) {
    if (key.empty() || key.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_-") != string::npos ||
        depth > 4)
        throw invalid_argument("invalid map name or recursive include");
    string file = "maps/" + key + ".map";
    ifstream stream(file);
    if (!stream)
        throw invalid_argument("Cannot open " + file);
    auto &n = w.network;
    string line;
    int index = 0;
    while (getline(stream, line)) {
        index++;
        istringstream row(line.substr(0, line.find('#')));
        string kind;
        if (!(row >> kind))
            continue;
        auto fail = [&]() {
            throw invalid_argument(file + ":" + to_string(index) + " invalid " + kind);
        };
        auto read = [&](auto &...items) {
            if (!(row >> ... >> items))
                fail();
        };
        auto title = [&]() {
            string value;
            getline(row >> ws, value);
            if (value.empty() || value.find_first_of("\r\t") != string::npos)
                fail();
            return value;
        };
        double x, y, r;
        int a, b;
        if (kind == "include") {
            string name;
            read(name);
            readMap(w, name, closure, depth + 1);
        } else if (kind == "name")
            w.name = title();
        else if (kind == "theme") {
            read(w.theme);
            if (w.theme != "cedar" && w.theme != "plain")
                fail();
        } else if (kind == "bounds")
            read(w.bounds[0], w.bounds[1], w.bounds[2], w.bounds[3]);
        else if (kind == "spawn") {
            read(x, y, r);
            w.spawn = {x, y, r, 0, elevation(x, y)};
        } else if (kind == "goal") {
            read(x, y);
            n.destinations.push_back({title(), pt(x, y)});
        } else if (kind == "node") {
            read(x, y);
            n.nodes.push_back(pt(x, y));
        } else if (kind == "road" || kind == "oneway") {
            read(a, b, r);
            link(n, a, b, r, kind == "oneway");
        } else if (kind == "roundabout") {
            read(x, y, r);
            if (r < 8 || r > 40)
                fail();
            int first = int(n.nodes.size());
            for (int j = 0; j < 4; j++) {
                double t = (j - 1) * numbers::pi / 2;
                n.nodes.push_back(pt(x + r * cos(t), y + r * sin(t)));
                Road turn{first + j, first + (j + 1) % 4, {}, true};
                for (int k = 0; k <= 12; k++) {
                    double angle = (j - 1 + k / 12.) * numbers::pi / 2;
                    turn.points.push_back(pt(x + r * cos(angle), y + r * sin(angle)));
                }
                n.roads.push_back(turn);
                double u = x + (r + 6) * cos(t) - 4.6 * sin(t), v = y + (r + 6) * sin(t) + 4.6 * cos(t);
                w.props.push_back({"yield", u, v, elevation(u, v), 1, .1, 2.6, t + numbers::pi});
            }
        } else if (kind == "stop" || kind == "signal") {
            read(a);
            w.junctions.push_back({a, kind});
        } else if (kind == "traffic") {
            read(w.count);
            if (w.count < 0 || w.count > 12)
                fail();
        } else if (kind == "loop") {
            vector<int> path;
            while (row >> a)
                path.push_back(a);
            if (!row.eof() || path.size() < 3 || path.front() != path.back())
                fail();
            w.loops.push_back(path);
        } else if (kind == "walk") {
            read(x, y);
            w.walk = pt(x, y);
        } else if (kind == "park") {
            read(x, y, r);
            w.parked.push_back({x, y, r, 0, elevation(x, y)});
        } else if (kind == "closure") {
            read(x, y, r);
            if (closure)
                for (int j = -1; j <= 1; j++) {
                    double u = x - 2.5 * j * sin(r), v = y + 2.5 * j * cos(r);
                    w.props.push_back({"barrier", u, v, elevation(u, v), .5, 2.4, 1.25, r});
                }
        } else if (kind == "prop") {
            Prop p{};
            read(p.kind, p.x, p.y, p.w, p.d, p.h, p.yaw);
            if (p.w <= 0 || p.d <= 0 || p.h <= 0 ||
                p.kind.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789") != string::npos)
                fail();
            p.z = elevation(p.x, p.y);
            w.props.push_back(p);
        } else
            fail();
        if (row >> kind)
            fail();
    }
}
} // namespace

World layout(const string &key, bool closure) {
    World w;
    readMap(w, key, closure, 0);
    auto &n = w.network;
    auto [xmin, ymin, xmax, ymax] = w.bounds;
    if (w.name.empty() || n.destinations.empty() || n.roads.empty() || n.destinations.size() > 99 ||
        xmin >= xmax || ymin >= ymax || xmax - xmin > 1600 || ymax - ymin > 1600 ||
        (w.count > 0 && w.loops.empty()) || w.count + w.parked.size() > 12)
        throw invalid_argument("Incomplete or oversized map " + key);
    auto validate = [&](double x, double y) {
        if (!(x >= xmin + 5 && y >= ymin + 5 && x <= xmax - 5 && y <= ymax - 5))
            throw invalid_argument("Map geometry beyond bounds in " + key);
    };
    validate(w.spawn.x, w.spawn.y);
    for (const auto &r : n.roads)
        for (auto p : r.points)
            validate(p.x, p.y);
    for (auto &d : n.destinations)
        validate(d.point.x, d.point.y);
    for (auto &[id, kind] : w.junctions) {
        if (id < 0 || size_t(id) >= n.nodes.size())
            throw invalid_argument("Missing junction node");
        for (auto &road : n.roads)
            if (road.a == id || road.b == id) {
                auto c = n.nodes.at(id),
                     p = road.a == id ? road.points[1] : road.points[road.points.size() - 2];
                double t = atan2(c.y - p.y, c.x - p.x),
                       x = c.x - mastSetback * cos(t) + mastLateral * sin(t),
                       y = c.y - mastSetback * sin(t) - mastLateral * cos(t);
                w.props.push_back({kind, x, y, elevation(x, y), 1, .16, kind == "signal" ? 4. : 2.6, t});
            }
    }
    return w;
}
Network cedar() {
    return layout("cedar", false).network;
}
} // namespace vd
