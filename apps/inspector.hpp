#pragma once
#include "core/driving/driver.hpp"
#include <iomanip>
#include <ostream>

namespace vd {
// Serialize only after control has run. No simulator actors, reference pose or
// scorer fields are available in this inspector.
inline void writeInspector(std::ostream &s, const Observation &observation, const Action &action,
                           const Driver *driver) {
    s << R"(,"slam":{"inliers":)" << observation.inliers << R"(,"keypoints":)" << observation.features
      << R"(,"depth":)" << observation.supported << "}";
    s << R"(,"command_steer":)" << action.steer;
    if (!driver || !driver->audit().planned)
        return;
    using namespace driving;
    auto &a = driver->audit();
    auto proposal = driver->proposal();
    auto sample = driver->demonstration();
    s << R"(,"decision":{"proposal":)" << std::quoted(modes[proposal.mode]) << R"(,"requested":)"
      << proposal.speed << R"(,"expert":)" << std::quoted(modes[sample.expert.mode])
      << R"(,"expertSpeed":)" << sample.expert.speed << R"(,"station":)" << a.station << R"(,"length":)"
      << a.length << R"(,"shift":)" << a.shift << R"(,"look":)" << a.look << R"(,"aim":[)" << a.target.x
      << ',' << a.target.y << ']' << R"(,"detoured":)" << (a.detoured ? "true" : "false")
      << R"(,"cells":)" << a.rememberedCells << R"(,"actors":)" << a.rememberedTracks;
    auto dictionary = [&](const auto &names, const auto &values) {
        s << '{';
        for (std::size_t i = 0; i < names.size(); ++i) {
            if (i)
                s << ',';
            s << std::quoted(names[i]) << ':' << values[i];
        }
        s << '}';
    };
    s << R"(,"votes":)";
    dictionary(modes, a.votes);
    s << R"(,"splits":)";
    dictionary(attributes, a.winningSplits);
    s << R"(,"inputs":)";
    dictionary(attributes, sample.x);
    s << R"(,"candidates":[)";
    bool sep = false;
    for (auto &c : a.candidates) {
        if (sep)
            s << ',';
        sep = true;
        s << R"({"offset":)" << c.offset << R"(,"allowed":)" << (c.allowed ? "true" : "false");
        if (c.allowed)
            s << R"(,"clearance":)" << c.clearance << R"(,"score":)" << c.score;
        s << '}';
    }
    s << "]}";
}
} // namespace vd
