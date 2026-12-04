#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

class MiracleMAlgo;

namespace recovery_probe {
using Q = std::vector<double>;
using Path = std::vector<Q>;
using Stop = std::function<bool()>;
constexpr double sample_period = 0.004;

struct RouteResult {
    bool ok = false;
    std::string reason;
    Path samples;  // Full configurations. Populated only for accepted routes.
    std::size_t first_invalid = 0;  // Index of the command or end of its incoming edge.
    Q first_invalid_full;
    std::size_t checks = 0;
    double length = 0;  // Sum of Euclidean distances in active joint space, radians.
};

void loadRouteLimits(const std::string& ccs_path);
void configureRouteModel(MiracleMAlgo& algo);
RouteResult directRoute(MiracleMAlgo& algo, bool left, const Q& start_full,
                        const Q& goal_arm, const Stop& stop = {});
RouteResult detourRoute(MiracleMAlgo& algo, bool left, const Q& start_full,
                        const Q& goal_arm, unsigned attempt_seed, const Stop& stop = {});
bool findCrossingFixture(MiracleMAlgo& algo, bool left, const Q& reference_full,
                         Q& start_full, Q& goal_arm);
}  // namespace recovery_probe
