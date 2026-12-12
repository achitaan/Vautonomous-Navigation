#include "core/perception/registration.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace vd::perception {
namespace {
constexpr double cameraX = 2.5, cameraY = .20, height = 1.25;
constexpr double stripeGap = 3.36; // center of yellow paint to center of right edge paint
constexpr double halfRoadLane = 1.8;

enum Paint { None, White, Yellow };
Paint paint(const uint8_t *p) {
    int r = p[0], g = p[1], b = p[2];
    if (r > 156 && g > 119 && r - g >= 20 && r - g < 84 && g - b > 56 && b < 120)
        return Yellow;
    if (r > 164 && g > 159 && b > 135 && std::abs(r - g) < 17 && std::abs(g - b) < 42)
        return White;
    return None;
}

struct Row {
    double z;
    std::vector<double> white;
    std::vector<double> yellow;
    bool crossing = false;
};

// Keep narrow stripes with a contrasting boundary against pavement. Measure
// widths in ground units so the same rules apply to either camera resolution.
Row scan(const Frame &f, int v) {
    const int W = f.width;
    const auto *row = f.left.data() + 3 * W * v;
    const double unit = height / (v + .5 - f.height * .5);
    Row result{unit * W * .5, {}, {}, false};
    double transverse = 0;
    for (int u = 0; u < W;) {
        int a = u++;
        Paint c = paint(row + 3 * a);
        if (c == None)
            continue;
        while (u < W && paint(row + 3 * u) == c)
            ++u;
        double width = (u - a) * unit;
        if (c == White && width > .30 && std::abs((u + a - W) * unit * .5) < 3.5)
            transverse += width;
        if (a < 2 || u + 2 >= W || width < .042 || width > .34)
            continue;
        auto gray = [&](int i) { return (row[i * 3] + row[i * 3 + 1] + row[i * 3 + 2]) / 3; };
        if (gray((a + u - 1) / 2) - std::min(gray(a - 2), gray(u + 1)) < 35)
            continue;
        double center = .5 * (a + u);
        if (c == White)
            result.white.push_back(center);
        // Double solid yellow lines share one center.
        else if (!result.yellow.empty() && (center - result.yellow.back()) * unit < .34)
            result.yellow.back() = .5 * (center + result.yellow.back());
        else
            result.yellow.push_back(center);
    }
    result.crossing = transverse > 1.45;
    return result;
}

struct Sample {
    double x, y, weight;
    bool paired;
};

struct Curve {
    double y = 0, slope = 0, quadratic = 0;
    double at(double x) const { return y + x * (slope + x * quadratic); }
};

// Fit a short ground-plane arc about the preview station, robust to sparse
// interruptions by tires, glyphs and painted road seams.
bool fit(const std::vector<Sample> &samples, Curve &curve) {
    for (int pass = 0; pass < 3; ++pass) {
        double a[3][4]{};
        for (auto &p : samples) {
            const double residual = std::abs(curve.at(p.x) - p.y);
            double w = p.weight;
            if (pass)
                w *= std::min(1., .048 / std::max(.001, residual));
            double row[]{1., p.x, p.x * p.x, p.y};
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 4; j++)
                    a[i][j] += w * row[i] * row[j];
        }
        for (int i = 0; i < 3; ++i) {
            if (a[i][i] < 1e-6)
                return false;
            double scale = a[i][i];
            for (int k = i; k < 4; k++)
                a[i][k] /= scale;
            for (int j = 0; j < 3; ++j)
                if (i != j) {
                    double factor = a[j][i];
                    for (int k = i; k < 4; k++)
                        a[j][k] -= factor * a[i][k];
                }
        }
        curve = {a[0][3], a[1][3], a[2][3]};
    }
    return true;
}

double median(std::vector<double> values) {
    auto mid = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), mid, values.end());
    return *mid;
}
} // namespace

LaneEstimate estimateLane(const Frame &frame) {
    LaneEstimate lane;
    const int width = frame.width, heightPx = frame.height;
    if (width < 320 || width > 4096 || heightPx < 180 || heightPx > 2160 ||
        frame.left.size() != size_t(width) * heightPx * 3)
        return lane;
    const double f = width * .5;
    // Approximately uniform spacing in meters avoids overweighting the hood.
    std::vector<Row> rows;
    std::vector<double> scales;
    int previous = heightPx, crossings = 0;
    for (int i = 0; i < 69; ++i) {
        double z = 2.7 + i * .12;
        int v = int(heightPx * .5 + f * height / z);
        if (v >= previous)
            continue;
        previous = v;
        Row row = scan(frame, v);
        if (row.crossing) {
            ++crossings;
            continue;
        }
        // Discard ambiguous pairings rather than latching onto another lane.
        int count = 0;
        double white = 0, yellow = 0, scale = 0;
        for (auto l : row.yellow)
            for (auto r : row.white) {
                double gap = (r - l) * row.z / f;
                if (gap < 2.92 || gap > 3.97)
                    continue;
                ++count;
                white = r;
                yellow = l;
                scale = stripeGap / gap;
            }
        if (count == 1) {
            row.white = {white};
            row.yellow = {yellow};
            scales.push_back(scale);
        } else
            row.yellow.clear();
        rows.push_back(std::move(row));
    }
    if (crossings >= 3 || scales.size() < 7)
        return lane;
    double scale = median(scales);
    if (scale < .87 || scale > 1.095)
        return lane;
    std::vector<double> scatter;
    for (double s : scales)
        scatter.push_back(std::abs(s - scale));
    if (median(scatter) > .045)
        return lane;

    // Both renderers use a 3.6 m driving lane, with the white line inset
    // from its outer edge. Pair spacing calibrates local image scale,
    // absorbing suspension height and the paint layer's elevation.
    std::vector<Sample> samples;
    double pairLo = 100, pairHi = -100;
    for (auto &row : rows) {
        if (row.yellow.empty())
            continue;
        double z = f * stripeGap / (row.white[0] - row.yellow[0]);
        if (std::abs(z / row.z - scale) > .08)
            continue;
        double x = z + cameraX - lane.preview;
        double y = cameraY + (f - row.yellow[0]) * z / f - halfRoadLane;
        samples.push_back({x, y, 1, true});
        pairLo = std::min(pairLo, x);
        pairHi = std::max(pairHi, x);
    }
    if (samples.size() < 7 || pairHi - pairLo < 1.1 || pairLo > 2.8 || pairHi < -.95)
        return lane;
    // Bridge gaps in dashed center paint with right-edge candidates only
    // if they agree with a nearby fully observed pair.
    size_t pairedCount = samples.size();
    for (auto &row : rows) {
        if (!row.yellow.empty())
            continue;
        double z = row.z * scale, x = z + cameraX - lane.preview;
        auto nearest =
            std::min_element(samples.begin(), samples.begin() + pairedCount,
                             [&](auto &a, auto &b) { return std::abs(a.x - x) < std::abs(b.x - x); });
        double best = 0;
        int count = 0;
        for (double u : row.white) {
            double y = cameraY + (f - u) * z / f + stripeGap - halfRoadLane;
            if (std::abs(y - nearest->y) < .14 + .28 * std::abs(nearest->x - x)) {
                best = y;
                ++count;
            }
        }
        if (count == 1)
            samples.push_back({x, best, .65, false});
    }
    Curve curve;
    if (samples.size() < 19 || !fit(samples, curve))
        return lane;
    int good = 0, paired = 0;
    double lo = 100, hi = -100, sq = 0;
    for (auto &p : samples) {
        double error = curve.at(p.x) - p.y;
        if (std::abs(error) > .118)
            continue;
        ++good;
        paired += p.paired;
        lo = std::min(lo, p.x);
        hi = std::max(hi, p.x);
        sq += error * error;
    }
    if (good < 18 || good < .80 * samples.size() || paired < 7 || lo > -.25 || hi < 2.1 ||
        hi - lo < 3.45 || std::abs(curve.slope) > .295 || std::abs(curve.quadratic) > .026)
        return lane;
    double rms = std::sqrt(sq / good);
    if (rms > .063)
        return lane;
    // The spacing inferred above was measured across the image, while
    // lane width is perpendicular to the tangent. Undo the secant factor.
    double secant = std::hypot(1., curve.slope);
    double dx = (lane.preview - cameraX) * (1. / secant - 1.);
    lane.offset = cameraY + (curve.at(dx) - cameraY) * secant;
    lane.heading = std::atan(curve.slope + 2 * curve.quadratic * dx);
    if (std::abs(lane.offset) > 1.9)
        return {};
    lane.support = paired;
    lane.confidence = std::clamp(
        (.60 + .20 * std::min(1., paired / 18.) + .20 * std::min(1., good / 44.)) * (1. - 4.5 * rms), 0.,
        1.);
    lane.valid = lane.confidence >= .55;
    return lane;
}

// A one-way bend can have a white outer edge without a yellow center stripe.
// Require both the rear axle and the observed edge to match the same link.
// Keep detections clear of junctions and only update the observable normal.
bool LaneRegistration::matchBend(const Network &map, const Pose &raw, const Frame &f) {
    if (f.width < 320 || f.width > 4096 || f.height < 180 || f.height > 2160 ||
        f.left.size() != size_t(f.width) * f.height * 3 || !std::isfinite(raw.x + raw.y + raw.yaw) ||
        raw.speed < 1)
        return false;
    double x = raw.x + shift.x, y = raw.y + shift.y;
    double c = std::cos(raw.yaw + yaw), s = std::sin(raw.yaw + yaw);
    const Road *link = nullptr;
    for (auto &road : map.roads) {
        if (!road.oneWay || road.points.size() < 3)
            continue;
        for (size_t i = 1; i < road.points.size(); ++i) {
            auto a = road.points[i - 1], b = road.points[i];
            double l = std::hypot(b.x - a.x, b.y - a.y);
            if (l < 1e-5)
                continue;
            double tx = (b.x - a.x) / l, ty = (b.y - a.y) / l;
            double u = (x - a.x) * tx + (y - a.y) * ty;
            double v = (y - a.y) * tx - (x - a.x) * ty;
            if (u < 0 || u > l || std::abs(v + 1.8) > 1.2 || c * tx + s * ty < std::cos(.20))
                continue;
            if (link && link != &road)
                return false;
            link = &road;
        }
    }
    if (!link)
        return false;
    auto &points = link->points;
    struct Reading {
        double error, tx, ty, depth;
    };
    std::vector<Reading> readings;
    const double focal = .5 * f.width;
    for (int v = int(.5 * f.height + focal * height / 8.5); v < f.height; v += 2) {
        auto row = scan(f, v);
        if (row.z < 2.7)
            break;
        if (row.crossing)
            return false;
        Reading best{1.45, 0, 0, 0};
        for (double u : row.white) {
            double lateral = cameraY + row.z * (focal - u) / focal;
            double px = x + c * (cameraX + row.z) - s * lateral,
                   py = y + s * (cameraX + row.z) + c * lateral;
            for (size_t i = 1; i < points.size(); ++i) {
                auto a = points[i - 1], b = points[i];
                double l = std::hypot(b.x - a.x, b.y - a.y);
                if (l < 1e-5)
                    continue;
                double tx = (b.x - a.x) / l, ty = (b.y - a.y) / l;
                double along = (px - a.x) * tx + (py - a.y) * ty;
                if (along < -.12 || along > l + .12 || c * tx + s * ty < std::cos(1.0))
                    continue;
                double X = a.x + along * tx, Y = a.y + along * ty;
                if (std::hypot(X - points.front().x, Y - points.front().y) < 4.6 ||
                    std::hypot(X - points.back().x, Y - points.back().y) < 4.6)
                    continue;
                double error = (py - a.y) * tx - (px - a.x) * ty + stripeGap;
                if (std::abs(error) < std::abs(best.error))
                    best = {error, tx, ty, row.z};
            }
        }
        if (best.depth > 0)
            readings.push_back(best);
    }
    if (readings.size() < 10 || readings.front().depth - readings.back().depth < 1.25)
        return false;
    std::vector<double> errors;
    for (auto &r : readings)
        errors.push_back(r.error);
    double d = median(errors);
    for (auto &e : errors)
        e = std::abs(e - d);
    // A small apparent offset can be due to the slope or suspension.
    if (median(errors) > .08 || std::abs(d) < .18)
        return false;
    auto r = readings[readings.size() / 2];
    double step = std::clamp(.35 * d, -.10, .10);
    shift.x += step * r.ty;
    shift.y -= step * r.tx;
    return true;
}
} // namespace vd::perception
