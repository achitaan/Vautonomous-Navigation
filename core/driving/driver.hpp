#pragma once
#include "core/types.hpp"
#include "policy.hpp"
#include <memory>

namespace vd {
class Driver {
    struct State;
    std::unique_ptr<State> state;
    Network roads;
    std::shared_ptr<const driving::Forest> policy;
    driving::Sample label{};
    driving::Decision raw{};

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
    std::vector<Point> occupied() const;
};
} // namespace vd
