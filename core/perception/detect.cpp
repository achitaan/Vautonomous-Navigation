#include "core/perception/model.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>

namespace vd::perception {
namespace {
enum Color : uint8_t { Other, Blue, Orange, Pink, Red, Green, Amber, White };

Color classify(const uint8_t *p) {
    int r = p[0], g = p[1], b = p[2];
    if (b > 130 && b > g * 1.6 && b > r * 2 && g < 145)
        return Blue;
    if (r > 145 && b > 125 && g * 2 < r && g * 2 < b)
        return Pink;
    if (r > 195 && g > 75 && g < 175 && b < 65 && r > g * 1.45)
        return Orange;
    if (r > 175 && g < 72 && b < 78)
        return Red;
    if (g > 210 && r < 77 && b < 85)
        return Green;
    if (r > 210 && g >= 175 && b < 75)
        return Amber;
    if (r >= 210 && g >= 210 && b >= 208)
        return White;
    return Other;
}

struct Blob {
    Color color;
    int l, r, t, b, n;
    int width() const { return r - l + 1; }
    int height() const { return b - t + 1; }
    double x() const { return (l + r + 1) * .5; }
    double y() const { return (t + b + 1) * .5; }
    double fill() const { return double(n) / width() / height(); }
};

struct Image {
    const std::vector<uint8_t> &rgb;
    int w, h;
    double forward, left, yaw;
    bool front;
    const uint8_t *pixel(int x, int y) const { return &rgb[3 * (x + y * w)]; }
    bool dark(int x, int y) const {
        const uint8_t *p = pixel(x, y);
        return std::max({p[0], p[1], p[2]}) < 112;
    }
    std::vector<Blob> components() const {
        std::vector<Color> mask(w * h);
        for (int i = 0; i < w * h; ++i)
            mask[i] = classify(&rgb[3 * i]);
        std::vector<Blob> result;
        std::vector<int> todo;
        for (int i = 0; i < w * h; ++i) {
            Color c = mask[i];
            if (!c || (!front && c > Pink && c != White))
                continue;
            Blob b{c, i % w, i % w, i / w, i / w, 0};
            mask[i] = Other;
            todo.push_back(i);
            while (!todo.empty()) {
                int id = todo.back();
                todo.pop_back();
                int x = id % w, y = id / w;
                b.l = std::min(b.l, x);
                b.r = std::max(b.r, x);
                b.t = std::min(b.t, y);
                b.b = std::max(b.b, y);
                ++b.n;
                for (int v = std::max(0, y - 1); v <= std::min(h - 1, y + 1); ++v)
                    for (int u = std::max(0, x - 1); u <= std::min(w - 1, x + 1); ++u)
                        if (mask[u + w * v] == c) {
                            mask[u + w * v] = Other;
                            todo.push_back(u + w * v);
                        }
            }
            if (b.n >= 6 && b.height() >= 2)
                result.push_back(b);
        }
        return result;
    }
};

// Stereo range from the central silhouette. Reject background disparities
// inconsistent with the projected object scale rather than accepting a pole
// behind an approaching vehicle or sign.
double range(const StereoFrame &s, const Blob &b, double expected, double tol) {
    std::vector<float> candidates;
    for (int v = (b.t + b.height() / 6) / 2; v <= (b.b - b.height() / 6) / 2; ++v)
        for (int u = (b.l + b.width() / 6) / 2; u <= (b.r - b.width() / 6) / 2; ++u) {
            float d = s.disparity[v * s.w + u];
            if (d <= 0 || d >= 96)
                continue;
            float z = s.w * .2 / d;
            if (std::abs(z - expected) < expected * tol)
                candidates.push_back(z);
        }
    if (candidates.size() < 4)
        return expected;
    auto mid = candidates.begin() + candidates.size() / 2;
    std::nth_element(candidates.begin(), mid, candidates.end());
    return *mid;
}

// The plate carries two printed digits. Validate a dark zero with an open
// center, then discriminate 3/4 by horizontal strokes and upper-left stroke.
std::string readPlate(const Image &image, const Blob &b) {
    if (b.width() < 12 || b.height() < 15 || b.fill() < .44 || b.width() < b.height() * .52 ||
        b.width() > b.height() * .96)
        return {};
    int top = b.b, bottom = b.t, left = b.r, right = b.l, dark = 0;
    for (int y = b.t + b.height() / 6; y <= b.b - b.height() / 6; ++y)
        for (int x = b.l + 1; x < b.r; ++x)
            if (image.dark(x, y)) {
                left = std::min(left, x);
                right = std::max(right, x);
                top = std::min(top, y);
                bottom = std::max(bottom, y);
                ++dark;
            }
    if (right - left < b.width() * .48 || bottom - top < b.height() * .19 ||
        dark < b.width() * b.height() * .05 || dark > b.width() * b.height() * .45)
        return {};
    auto coverage = [&](double x0, double y0, double x1, double y1) {
        int n = 0, hits = 0;
        for (int y = top + std::lround((bottom - top) * y0); y <= top + std::lround((bottom - top) * y1);
             ++y)
            for (int x = left + std::lround((right - left) * x0);
                 x <= left + std::lround((right - left) * x1); ++x) {
                ++n;
                hits += image.dark(x, y);
            }
        return double(hits) / n;
    };
    if (coverage(.71, .38, .85, .62) > .38 || coverage(.94, .26, 1., .72) < .36 ||
        coverage(.62, 0, .91, .12) < .23)
        return {};
    double bars = coverage(.1, 0, .3, .10) + coverage(.1, .90, .3, 1.);
    double edge = coverage(0, .16, .07, .43);
    if (bars > .85 && bars > edge + .25)
        return "speed30";
    if (edge > .25 || bars < .45)
        return "speed40";
    return {};
}

void readSign(const Image &image, const Blob &b, const StereoFrame &s, const Pose &p, Detections &out) {
    if (b.y() > image.h * .52 || b.width() < 3 || b.height() < 3 || b.width() > image.w * .42 ||
        b.l == 0 || b.r == image.w - 1 || b.t == 0)
        return;
    double f = image.w / 2., aspect = double(b.width()) / b.height();
    std::string kind;
    double depth = 0;
    if (b.color == White) {
        kind = readPlate(image, b);
        if (kind.empty())
            return;
        depth = f * 1.20 / b.height();
    } else {
        if (aspect < .55 || aspect > 1.65)
            return;
        int dark = 0, total = 0;
        int margin = std::max(1, b.width() / 5);
        for (int y = std::max(0, b.t - margin); y <= std::min(image.h - 1, b.b + margin); ++y)
            for (int x = std::max(0, b.l - margin); x <= std::min(image.w - 1, b.r + margin); ++x) {
                if (x >= b.l && x <= b.r && y >= b.t && y <= b.b)
                    continue;
                ++total;
                dark += image.dark(x, y);
            }
        if (b.fill() > .48 && dark > .43 * total &&
            image.pixel((b.l + b.r) / 2, (b.t + b.b) / 2)[0] +
                    image.pixel((b.l + b.r) / 2, (b.t + b.b) / 2)[1] >
                209) {
            kind = b.color == Red ? "red" : b.color == Green ? "green" : "yellow";
            depth = f * .34 / b.height();
            double lampHeight = kind == "red" ? 2.43 : kind == "yellow" ? 2.05 : 1.67;
            // On a curve a distant STOP sign can occupy a few red pixels
            // against a dark background. At the range implied by a lens
            // that would put the lamp almost level with the optical axis.
            // Leave ample margin for grades, suspension and pixel rounding.
            double apparentHeight = (image.h * .5 - b.y()) * depth / f;
            if (apparentHeight < .30 * lampHeight)
                return;
            double yDepth = f * lampHeight / std::max(1., image.h * .5 - b.y());
            if (std::abs(yDepth - depth) < depth * .35)
                depth = .65 * yDepth + .35 * depth;
        } else if (b.color == Red && b.width() >= 8 && b.height() >= 8) {
            int upper = 0, lower = 0, white = 0;
            for (int y = b.t; y <= b.b; ++y)
                for (int x = b.l; x <= b.r; ++x) {
                    Color c = classify(image.pixel(x, y));
                    if (c == Red)
                        (y < b.y() ? upper : lower)++;
                    if (c == White)
                        ++white;
                }
            if (upper > 1.3 * lower && b.fill() < .52)
                kind = "yield";
            else if (b.fill() > .37 && white >= 3)
                kind = "stop";
            else
                return;
            depth = f * (kind == "stop" ? .90 : .99) / b.width();
        } else
            return;
    }
    if (depth < 1. || depth > 65.)
        return;
    depth = .6 * depth + .4 * range(s, b, depth, .21);
    Point pos = project(p, image.forward + depth, image.left + (f - b.x()) * depth / f);
    out.signs.push_back({kind, pos.x, pos.y, std::clamp(.6 + .015 * b.height(), .6, .99)});
}

// Connected orange stripes are separated by white bands. Group touching
// orange/white regions, then verify both colors cover the same striped face.
// Headlamps on an orange vehicle occupy too little area to pass this test.
void barriers(const Image &im, std::vector<Blob> &blobs, const StereoFrame &s, const Pose &p,
              Detections &out) {
    for (size_t i = 0; i < blobs.size(); ++i) {
        if (blobs[i].color != Orange || blobs[i].n < 12)
            continue;
        std::vector<size_t> group{i};
        Blob box = blobs[i];
        int orange = 0, white = 0;
        for (size_t k = 0; k < group.size(); ++k) {
            auto &a = blobs[group[k]];
            (a.color == Orange ? orange : white) += a.n;
            box.l = std::min(box.l, a.l);
            box.r = std::max(box.r, a.r);
            box.t = std::min(box.t, a.t);
            box.b = std::max(box.b, a.b);
            for (size_t j = 0; j < blobs.size(); ++j) {
                auto &b = blobs[j];
                if (b.color != (a.color == Orange ? White : Orange) || b.n < 8 || b.r < a.l - 1 ||
                    b.l > a.r + 1 || b.b < a.t - 1 || b.t > a.b + 1 ||
                    std::find(group.begin(), group.end(), j) != group.end())
                    continue;
                group.push_back(j);
            }
        }
        double area = box.height() * box.width();
        if (group.size() < 4 || std::min(orange, white) < .22 * area || box.height() < 6 ||
            box.width() < box.height() * .8 || box.b <= im.h / 2)
            continue;
        double f = im.w * .5, depth = f * 1.25 / box.height();
        if (im.front)
            depth = range(s, box, depth, .20);
        depth += .25;
        if (depth > 55)
            continue;
        double lateral = (f - box.x()) * depth / f;
        auto pos = project(p, im.forward + depth * std::cos(im.yaw) - lateral * std::sin(im.yaw),
                           im.left + depth * std::sin(im.yaw) + lateral * std::cos(im.yaw));
        out.objects.push_back(
            {0, "barrier", pos.x, pos.y, 0, 0, std::clamp(.5 * box.width() * depth / f, .55, 4.), .90});
        for (auto j : group)
            blobs[j].color = Other;
    }
}

void readObject(const Image &im, const Blob &b, const StereoFrame &s, const Pose &p, Detections &out) {
    if (b.n < 10 || b.b < im.h * .47 || b.height() < 3 || b.width() < 2 || b.color == Other)
        return;
    bool person = b.color == Pink;
    if (person ? b.height() < b.width() : b.width() < b.height() * .65)
        return;
    double f = im.w * .5;
    double bottom = std::max(1., b.b + 1. - im.h * .5);
    // Body paint ends at 27 cm, and the pedestrian jacket at 64 cm.
    double z = f * (person ? .61 : .98) / bottom;
    if (person && b.b != im.h - 1)
        z = .4 * z + .6 * f * .82 / b.height();
    if (b.b == im.h - 1)
        z = std::min(z, 1.8);
    if (im.front) {
        // At long range a fraction of a pixel moves stereo range by meters.
        // Blend the visible contact-height estimate with gated stereo.
        double stereo = range(s, b, z, .20);
        z = z < 15 ? .65 * z + .35 * stereo : .92 * z + .08 * stereo;
    }
    if (z < .4 || z > 58)
        return;
    double apparent = b.width() * z / f;
    if (!person && apparent < .6 && b.l > 0 && b.r < im.w - 1)
        return;
    bool cropped = b.l == 0 || b.r == im.w - 1;
    // A clipped silhouette pulls its center toward the image middle. Once
    // only a sliver remains, the adjacent view or track prediction is better.
    if (cropped && apparent < (person ? .24 : .95))
        return;
    double extra = person ? .0 : apparent < 2.65 && !cropped ? 2.05 : .90;
    double x = z + extra, y = (f - b.x()) * x / f;
    // When a vehicle exits the forward view, only the leading corner is
    // visible. The side camera and existing track cover this handover.
    if (!person && im.front && cropped && b.width() < .4 * im.w)
        return;
    if (!person && im.front && !cropped && apparent < 3.4) {
        // For a head-on or rear view the outer bumper corner and the lower
        // edge are on the same depth plane. Use that corner to avoid bias
        // from the increasingly visible side panel of a passing vehicle.
        x = z + 2.05;
        if (b.x() < f)
            y = (f - b.l) * z / f - .9;
        else
            y = (f - b.r - 1) * z / f + .9;
    }
    if (!person && cropped && !im.front && std::abs(im.yaw) < 2) {
        x = z + .9;
        if (b.l == 0 && b.r != im.w - 1)
            y = (f - b.r - 1) * z / f + 2.05;
        if (b.r == im.w - 1 && b.l != 0)
            y = (f - b.l) * z / f - 2.05;
    }
    auto pos = project(p, im.forward + x * std::cos(im.yaw) - y * std::sin(im.yaw),
                       im.left + x * std::sin(im.yaw) + y * std::cos(im.yaw));
    Track obs{
        0, person ? "person" : "car", pos.x, pos.y, 0, 0, person ? .38 : 1.05, im.front ? .85 : .66};
    if (im.front) {
        for (int u = std::max(0, b.l / 2 - 2); u <= std::min(s.w - 1, b.r / 2 + 2); ++u) {
            out.movingColumns[u] = true;
            auto &depth = out.movingDepth[u];
            if (depth == 0 || z < depth)
                depth = z;
        }
    }
    for (auto &other : out.objects)
        if (other.kind == obs.kind &&
            std::hypot(other.x - pos.x, other.y - pos.y) < (person ? .65 : 2.15))
            return;
    out.objects.push_back(obs);
}
} // namespace

Detections detect(const Frame &frame, const StereoFrame &s, const Pose &p) {
    Detections result;
    result.movingColumns.resize(s.w);
    result.movingDepth.resize(s.w);
    constexpr double pi = std::numbers::pi;
    for (auto im : {Image{frame.left, frame.width, frame.height, 2.5, .2, 0, true},
                    Image{frame.port, 320, 180, 1, .85, pi / 2, false},
                    Image{frame.starboard, 320, 180, 1, -.85, -pi / 2, false},
                    Image{frame.rear, 320, 180, -.9, 0, pi, false}}) {
        if (im.rgb.empty())
            continue;
        auto blobs = im.components();
        barriers(im, blobs, s, p, result);
        for (auto &b : blobs) {
            if (b.color <= Pink)
                readObject(im, b, s, p, result);
            else if (im.front)
                readSign(im, b, s, p, result);
        }
    }
    return result;
}

} // namespace vd::perception
