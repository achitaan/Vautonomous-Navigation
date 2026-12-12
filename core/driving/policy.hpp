#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace vd::driving {
// All inputs come from camera observations and the selected route. No absolute
// coordinates, actor IDs, scenario IDs or simulation time enter the learner.
inline constexpr std::array attributes{
    "speed_mps",        "limit_mps", "curvature_inv_m", "visible_m",   "goal_m",
    "lead_m",           "lead_mps",  "conflict_m",      "conflict_s",  "red_m",
    "stop_m",           "yield_m",   "blocked_m",       "stop_held_s", "junction_m",
    "signal_uncertain", "offset_m",  "confidence"};
using Features = std::array<float, attributes.size()>;
enum Mode { CRUISE, FOLLOW, YIELD, STOP, WAIT, ARRIVE, CAUTION, COUNT };
inline constexpr std::array modes{"CRUISE", "FOLLOW", "YIELD", "STOP", "WAIT", "ARRIVE", "CAUTION"};
struct Decision {
    Mode mode = STOP;
    double speed = 0, confidence = 1;
};
struct Sample {
    Features x;
    Decision expert;
};

// Multi-output randomized CART. The same tree predicts the maneuver and
// continuous target speed. Text serialization is independent of CPU layout.
class Forest {
    struct Node {
        int column = -1, left = -1, right = -1;
        float split = 0, speed = 0;
        int mode = STOP;
    };
    std::vector<std::vector<Node>> trees;

  public:
    bool empty() const { return trees.empty(); }
    Decision predict(const Features &x) const;
    Decision predict(const Features &x, std::array<int, COUNT> &votes,
                     std::array<int, attributes.size()> &winningSplits) const;
    void fit(const std::vector<Sample> &rows, std::uint32_t seed);
    void save(const std::string &filename) const;
    void load(const std::string &filename);
};
} // namespace vd::driving
