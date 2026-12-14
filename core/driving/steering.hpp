#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <numeric>
#include <stdexcept>
#include <string>

namespace vd::driving {
// Only navigation estimates enter this vector. Positive errors call for a left turn.
using SteeringInput = std::array<float, 7>;
inline constexpr double steeringLock = .52;

class SteeringPolicy {
    std::array<double, 5> weights{};

  public:
    explicit SteeringPolicy(const std::string &path) {
        std::ifstream file(path);
        std::string tag;
        if (!(file >> tag) || tag != "VD_STEER_1")
            throw std::invalid_argument("Missing or incompatible steering checkpoint: " + path);
        for (auto &w : weights)
            if (!(file >> w) || !std::isfinite(w) || std::abs(w) > 100)
                throw std::invalid_argument("Invalid steering coefficient");
        if (file >> tag)
            throw std::invalid_argument("Unexpected steering checkpoint data");
    }
    std::array<double, 5> contributions(const SteeringInput &x) const {
        auto angles = weights;
        for (size_t i = 0; i < angles.size(); ++i)
            angles[i] *= x[i] * steeringLock;
        return angles;
    }
    double operator()(const SteeringInput &x) const {
        double u = std::inner_product(weights.begin(), weights.end(), x.begin(), 0.);
        return steeringLock * std::clamp(u, -1., 1.);
    }
};
} // namespace vd::driving
