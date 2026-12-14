#pragma once
#include "core/types.hpp"
#include "policy.hpp"
#include "steering.hpp"
#include <memory>

namespace vd {
namespace driving {
struct Candidate {
    // Disabled offsets are not evaluated. Their numeric results stay zero.
    double offset = 0, clearance = 0, score = 0;
    bool allowed = false;
};
struct Audit {
    // A snapshot of this observation only. planned means the local planner ran,
    // even if a stop was requested. detoured marks a change of global route.
    bool planned = false, detoured = false;
    double station = 0, length = 0, shift = 0, look = 0;
    Point target{}; // Actual pure-pursuit target, clamped to the end of the route.
    int rememberedCells = 0, rememberedTracks = 0;
    std::vector<Candidate> candidates;
    // Raw forest output before supervision. Entries stay zero for the expert.
    std::array<int, COUNT> votes{};
    // Split visits in trees voting for the winning maneuver, in attributes order.
    // A feature may occur more than once on a path. Counts do not imply causality.
    std::array<int, attributes.size()> winningSplits{};
};
} // namespace driving
class Driver {
    struct State;
    std::unique_ptr<State> state;
    Network roads;
    std::shared_ptr<const driving::Forest> policy;
    driving::Sample label{};
    driving::Decision raw{};
    driving::Audit trace{};

  public:
    // Empty weights explicitly selects the deterministic demonstrator.
    Driver(const Network &, const std::string &weights);
    Driver(const Network &, std::shared_ptr<const driving::Forest>);
    ~Driver();
    void reset();
    void goal(Point);
    Action step(const Observation &);
    // The shadow label is recorded for DAgger and auditing only. The supervisor
    // is a separate set of constraints and never substitutes the expert action.
    driving::Sample demonstration() const { return label; }
    driving::Decision proposal() const { return raw; }
    const driving::Audit &audit() const { return trace; }
    std::vector<Point> occupied() const;
    // Read after step(), with the same observation. No change to the planner clock.
    driving::SteeringInput steeringInput(const Observation &) const;
    // Upper bound for an external speed proposal, independent of expert/forest votes.
    double speedCeiling() const;
};
} // namespace vd
