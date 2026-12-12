#include "camera.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vd {
using namespace std;
namespace {
struct RGB {
    int r, g, b;
};
unsigned hash2(int i, int j) {
    unsigned a = unsigned(i) * 2891336453u ^ unsigned(j) * 747796405u;
    a = ((a >> ((a >> 28) + 4)) ^ a) * 277803737u;
    return (a >> 22) ^ a;
}
int noise(double u, double v) {
    return int(hash2(int(floor(u)), int(floor(v))) % 101) - 50;
}
RGB shade(RGB c, int n) {
    return {c.r + n, c.g + n, c.b + n};
}
} // namespace
CameraRig::CameraRig(const World &w)
    : world(w), xmin(w.bounds[0]), ymin(w.bounds[1]), width(10 * (w.bounds[2] - xmin)),
      height(10 * (w.bounds[3] - ymin)), surface(width * height) {
    // 10 cm road material atlas. World-space pavement texture is sampled separately.
    for (const auto &r : w.network.roads) {
        double arc = 0;
        for (size_t j = 1; j < r.points.size(); j++) {
            auto a = r.points[j - 1], b = r.points[j];
            double dx = b.x - a.x, dy = b.y - a.y, l = hypot(dx, dy);
            for (int i = int(10 * (a.x - xmin)) - 80; i <= int(10 * (a.x - xmin)) + 80; i++)
                for (int k = int(10 * (a.y - ymin)) - 80; k <= int(10 * (a.y - ymin)) + 80; k++) {
                    if (i < 0 || i >= width || k < 0 || k >= height)
                        continue;
                    double x = i * .1 + xmin - a.x, y = k * .1 + ymin - a.y;
                    double s = clamp((x * dx + y * dy) / l, 0., l),
                           d = hypot(x - s * dx / l, y - s * dy / l);
                    if (d > 4.3)
                        continue;
                    auto &cell = surface[k * width + i];
                    cell = max<int>(cell, d > 3.65 ? 1 : 2);
                    if (s > 0 && s < l) {
                        if (abs(d - 3.35) < .085)
                            cell = 3;
                        if (d < .11 && fmod(arc + s, 6.) < 3.5)
                            cell = 4;
                    }
                }
            arc += l;
        }
    }
}

void CameraRig::draw(vector<uint8_t> &image, const Pose &pose, const vector<Actor> &actors, double time,
                     double mount, double baseline, double angle, int W, int H) const {
    image.resize(W * H * 3);
    double f = W * .5, cy = H * .5, c = cos(pose.yaw + angle), s = sin(pose.yaw + angle);
    double cx = pose.x + mount * cos(pose.yaw) - baseline * sin(pose.yaw);
    double y0 = pose.y + mount * sin(pose.yaw) + baseline * cos(pose.yaw);
    double ground = elevation(cx, y0), slope = (elevation(cx + c, y0 + s) - ground);
    vector<float> depth(W * H, 1e5f);
    auto paint = [&](int i, double z, RGB rgb) {
        if (z > depth[i])
            return;
        depth[i] = z;
        int a = i * 3;
        image[a] = clamp(rgb.r, 0, 255);
        image[a + 1] = clamp(rgb.g, 0, 255);
        image[a + 2] = clamp(rgb.b, 0, 255);
    };
    // The silhouette is constant down a column. Evaluate angular functions
    // once per column instead of repeating them at every sky pixel.
    vector<double> crest(W);
    vector<RGB> ridge(W);
    for (int u = 0; u < W; ++u) {
        double t = atan((u + .5 - f) / f) - pose.yaw - angle;
        crest[u] = cy - H * (.12 + .049 * sin(t * 11) + .025 * sin(t * 19) + .008 * cos(t * 89));
        ridge[u] = shade({94, 129, 132}, int(17 * sin(t * 31)));
    }
    // Intersect each scanline with the local road tangent. Every pixel has
    // a consistent world location in both cameras, even during a turn.
    for (int v = 0; v < H; v++) {
        double z = 1.25 * f / (v + .5 - cy);
        if (v < cy || z > 160) {
            RGB sky = shade({139, 191, 223}, int(v * 65. / H));
            for (int u = 0; u < W; u++)
                paint(v * W + u, 10000, v < crest[u] ? sky : ridge[u]);
            continue;
        }
        double step = z / f, x = cx + c * z - s * (z - .5 * step), y = y0 + s * z + c * (z - .5 * step);
        for (int u = 0; u < W; u++, x += s * step, y -= c * step) {
            int a = int((x - xmin) * 10 + .5), b = int((y - ymin) * 10 + .5);
            int k = a >= 0 && a < width && b >= 0 && b < height ? surface[b * width + a] : 0;
            int g = noise(x * 5, y * 5) / 2 + noise(x * 22, y * 22) / 3 + noise(x * 1.34, y * 1.34) / 4;
            RGB color = k == 0   ? RGB{100, 143, 69}
                        : k == 1 ? RGB{180, 157, 124}
                        : k == 2 ? RGB{93, 96, 100}
                        : k == 3 ? RGB{232, 233, 212}
                                 : RGB{243, 190, 59};
            paint(v * W + u, z, shade(color, g));
        }
    }
    // Vertical faces are perspective-correct strips with a per-pixel depth test.
    auto face = [&](double x, double y, double bottom, double ax, double ay, double w, double h,
                    auto material) {
        double dx = x - cx, dy = y - y0, z = c * dx + s * dy, l = s * dx - c * dy;
        double dz = c * ax + s * ay, dl = s * ax - c * ay;
        if (z + abs(dz * w * .5) < .15 || z > 125)
            return;
        double l0 = -w * .5, l1 = w * .5;
        if (z + dz * l0 < .15)
            l0 = (.15 - z) / dz;
        if (z + dz * l1 < .15)
            l1 = (.15 - z) / dz;
        double a = f + f * (l + dl * l0) / (z + dz * l0), b = f + f * (l + dl * l1) / (z + dz * l1);
        for (int u = max(0, int(ceil(min(a, b) - .5))); u < min(W, int(ceil(max(a, b) - .5))); u++) {
            double q = (u + .5 - f) / f, t = (q * z - l) / (dl - q * dz), dist = z + t * dz;
            if (dist < .15 || !isfinite(t))
                continue;
            double base = cy + (1.25 + ground - bottom + slope * dist) * f / dist;
            for (int v = max(0, int(ceil(base - f * h / dist - .5))); v < min(H, int(ceil(base - .5)));
                 v++) {
                if (depth[v * W + u] < dist)
                    continue;
                double height = (base - v - .5) * dist / f;
                RGB col = material(t, height);
                if (col.r >= 0)
                    paint(v * W + u, dist, col);
            }
        }
    };
    auto box = [&](double x, double y, double z, double w, double d, double h, double yaw, auto mat) {
        double a = cos(yaw), b = sin(yaw);
        for (int dir : {-1, 1}) {
            face(x + dir * w * .5 * a, y + dir * w * .5 * b, z, b, -a, d, h, mat);
            face(x - dir * d * .5 * b, y + dir * d * .5 * a, z, a, b, w, h, mat);
        }
    };
    constexpr RGB skip{-1, 0, 0}, white{242, 240, 220}, dark{31, 38, 46}, red{246, 37, 33};
    for (const auto &p : world.props) {
        double x = p.x, y = p.y, z = p.z, w = p.w, d = p.d, h = p.h;
        double dx = x - cx, dy = y - y0, dist = dx * c + dy * s;
        if (dist < -w || dist > 120 || abs(dx * s - dy * c) > dist + w + d)
            continue;
        int seed = noise(x, y);
        if (p.kind == "pine") {
            face(x, y, z, s, -c, w, h, [&](double t, double k) {
                double a = k / h, b = abs(t) / w;
                if (a < .21 && b < .048)
                    return shade({82, 54, 38}, noise(t * 10, k * 7) / 2);
                double fringe = (1. - a) * .38 + .14 * fmod(a * 4, 1.);
                if (a < .15 || b > fringe || b > (1 - a) * .9)
                    return skip;
                return shade({50, 102, 66},
                             noise(t * 6 + seed, k * 7) / 2 + seed / 3 + int(40 * a - 23));
            });
        } else if (p.kind == "rock" || p.kind == "house" || p.kind == "barn") {
            box(x, y, z, w, d, h, p.yaw, [&](double t, double k) {
                if (p.kind == "rock")
                    return shade({102, 101, 93}, noise(t * 6, k * 6));
                if (k > h * .81)
                    return shade({62, 65, 71}, noise(t * 7, k * 8) / 3);
                if (fmod(t + 36., 2.5) < 1.1 && fmod(k, 2.5) > .67 && fmod(k, 2.5) < 1.96)
                    return shade(dark,
                                 abs(fmod(t + 36., 2.5) - .55) < .055 || abs(fmod(k, 2.5) - 1.4) < .07
                                     ? 165
                                     : 10);
                return shade(p.kind == "barn" ? RGB{151, 65, 45} : RGB{208, 181, 134},
                             noise(t * 4, k * 9) / 3 + seed / 2);
            });
        } else if (p.kind == "fence") {
            face(x, y, z, 1, 0, w, h, [&](double t, double k) {
                if (abs(t) < w * .47 && abs(k - h * .82) > .085 && abs(k - h * .36) > .082)
                    return skip;
                return shade({146, 107, 75}, noise(t * 8 + seed, k * 18) / 2 + seed / 2);
            });
        } else if (p.kind == "post" || p.kind == "barrier") {
            box(x, y, z, w, d, h, p.yaw, [&](double t, double k) {
                if (p.kind == "barrier")
                    return (int((t + 4 + k) * 3) % 2) ? RGB{255, 128, 15} : white;
                return k > h * .69 && k < h * .9 ? dark : shade(white, noise(t * 12, k * 8) / 3);
            });
        } else {
            bool lamp = p.kind == "signal";
            double mid = lamp ? 3.3 : 2.1;
            // The support ends at the housing. Drawing a full-height pole
            // through a coplanar lens can split a single lamp in the image.
            face(x, y, z, s, -c, .09, mid - .6, [](double, double) { return RGB{82, 84, 81}; });
            face(x, y, z + mid - .6, sin(p.yaw), -cos(p.yaw), lamp ? .44 : w, 1.2,
                 [&](double t, double k) {
                     if (dx * cos(p.yaw) + dy * sin(p.yaw) <= 0)
                         return dark;
                     double v = .6 - k;
                     if (lamp) {
                         auto phase = string_view(signal(time, p.yaw));
                         int j = clamp(int(round(v / .38)), -1, 1);
                         if (hypot(t, v - .38 * j) > .17)
                             return dark;
                         if (j == -1 && phase == "red")
                             return red;
                         if (j == 1 && phase == "green")
                             return RGB{20, 250, 41};
                         if (j == 0 && phase == "yellow")
                             return RGB{252, 228, 24};
                         return RGB{15, 18, 22};
                     }
                     if (p.kind == "stop") {
                         double a = max({abs(t), abs(v), (abs(t) + abs(v)) * .7071});
                         if (a > .5)
                             return skip;
                         if (a > .45)
                             return white;
                         if (abs(v) < .08 && abs(t) < .36 && fmod(t + 1.08, .18) < .125)
                             return white;
                         return red;
                     }
                     if (p.kind == "yield") {
                         if (v < -.36 || abs(t) > (.54 - v) * .55)
                             return skip;
                         return v < -.23 || abs(t) > (.30 - v) * .55 ? red : white;
                     }
                     int i = int(floor((t + .36) * 12 / .72)), j = int(floor((v + .27) * 7 / .54));
                     if (i < 0 || i >= 12 || j < 0 || j >= 7)
                         return white;
                     bool ink = i >= 7 ? (i == 7 || i == 11 || j == 0 || j == 6)
                                       : i < 5 && (p.kind == "speed30"
                                                       ? (j % 3 == 0 || i == 4)
                                                       : (i == 4 || j == 3 || (i == 0 && j < 3)));
                     return ink ? dark : white;
                 });
        }
    }
    for (auto &a : actors) {
        auto p = a.pose;
        if (a.kind == "person") {
            face(p.x, p.y, p.z, s, -c, .55, 1.75, [&](double t, double k) {
                if (k > 1.46)
                    return abs(t) < .14 ? RGB{161, 119, 85} : skip;
                return k > .64 ? RGB{215, 35, 195} : dark;
            });
        } else {
            RGB paint = a.id % 2 ? RGB{32, 92, 224} : RGB{255, 128, 15};
            box(p.x, p.y, p.z, 4.1, 1.8, 1.02, p.yaw, [&](double t, double k) {
                if (k < .27)
                    return dark;
                if (k > .61 && k < .79 && abs(t) > .55 && abs(t) < .85)
                    return white;
                return paint;
            });
            box(p.x - .15 * cos(p.yaw), p.y - .15 * sin(p.yaw), p.z + 1.02, 2.5, 1.64, .49, p.yaw,
                [&](double, double h) { return h > .4 ? paint : dark; });
        }
    }
}
Frame CameraRig::capture(const Pose &p, const vector<Actor> &actors, double t, int width,
                         bool surround) const {
    if (width < 288 || width > 1920 || width % 32 != 0)
        throw invalid_argument("camera width");
    Frame out;
    out.width = width;
    out.height = width * 9 / 16;
    out.time = t;
    draw(out.left, p, actors, t, 2.5, .2, 0, width, out.height);
    draw(out.right, p, actors, t, 2.5, -.2, 0, width, out.height);
    if (surround) {
        draw(out.port, p, actors, t, 1, .85, numbers::pi / 2, 320, 180);
        draw(out.starboard, p, actors, t, 1, -.85, -numbers::pi / 2, 320, 180);
        draw(out.rear, p, actors, t, -.9, 0, numbers::pi, 320, 180);
    }
    return out;
}
} // namespace vd
