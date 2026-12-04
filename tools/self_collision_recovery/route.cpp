#include "route.hpp"

#include "motion_control_pkg/miracle_m_algo.hpp"
#include "motion_control_pkg/motion/joint_space_control.hpp"
#include <ompl/datastructures/NearestNeighborsLinear.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>

namespace recovery_probe {
namespace {
namespace motion = motion_control_pkg::motion;
namespace ob = ompl::base;
namespace og = ompl::geometric;
constexpr std::size_t dof = 7;
constexpr double speed_scale = 0.4;
constexpr double max_command_edge = 0.01;  // rad per joint per validation interval

struct ArmLimits {
    Q lower, upper, velocity, acceleration, jerk;
    motion::CcsJoint67Table wrist{};
};
std::array<ArmLimits, 2> sdk_limits;
bool limits_loaded = false;

Q readRow(std::istream& file, std::size_t count) {
    std::string line;
    if (!std::getline(file, line)) throw std::runtime_error("incomplete CCS file");
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream fields(line);
    Q values;
    double number;
    while (fields >> number) values.push_back(number);
    if (!fields.eof() || values.size() != count ||
        !std::all_of(values.begin(), values.end(), [](double x){ return std::isfinite(x); }))
        throw std::runtime_error("unexpected CCS row format");
    return values;
}

ArmLimits modelLimits(MiracleMAlgo& algo, bool left) {
    if (!limits_loaded) throw std::logic_error("loadRouteLimits must run before workers");
    auto limits = sdk_limits[left ? 0 : 1];
    if (!algo.getChainJointsLimt(left ? 0 : 1, limits.lower, limits.upper))
        throw std::runtime_error("cannot read effective model limits");
    Q urdf_velocity;
    if (!algo.getChainVelocityLimits(left ? 0 : 1, urdf_velocity) || urdf_velocity.size() != dof)
        throw std::runtime_error("cannot read URDF velocity limits");
    for (std::size_t j = 0; j < dof; ++j)
        limits.velocity[j] = std::min(limits.velocity[j], urdf_velocity[j] * speed_scale);
    return limits;
}

Q interpolate(const Q& a, const Q& b, double t) {
    Q q(a.size());
    for (std::size_t j = 0; j < a.size(); ++j) q[j] = a[j] + t * (b[j] - a[j]);
    return q;
}

double maxDelta(const Q& a, const Q& b) {
    if (a.size() != b.size()) return std::numeric_limits<double>::infinity();
    double delta = 0;
    for (std::size_t j = 0; j < a.size(); ++j) {
        if (!std::isfinite(a[j]) || !std::isfinite(b[j]))
            return std::numeric_limits<double>::infinity();
        delta = std::max(delta, std::abs(a[j] - b[j]));
    }
    return delta;
}

struct Scene {
    MiracleMAlgo& algo;
    bool left;
    const Q& reference;
    ArmLimits limits;
    const Stop& stop;
    bool stopped() const { return stop && stop(); }

    // Only the active arm changes. Check the remainder of the supplied start
    // for full-model limits as well, so a rejection by Coal is identifiable.
    bool valid(const Q& arm, RouteResult& result, Q& full) const {
        if (stopped()) { result.reason = "stopped"; return false; }
        if (arm.size() != dof || !algo.mergeSingleArmJoints(left, reference, arm, full)) {
            result.reason = "invalid dimensions"; return false;
        }
        ++result.checks;
        motion::JointVector target;
        std::copy(arm.begin(), arm.end(), target.begin());
        const auto checked = motion::validateJointTarget(target, limits.lower, limits.upper, limits.wrist);
        if (!checked.valid) { result.reason = checked.error_message; return false; }
        const auto& model = algo.getModel();
        for (Eigen::Index j = 0; j < model.nq; ++j) {
            if (!std::isfinite(full[j]) || full[j] < model.lowerPositionLimit[j] ||
                full[j] > model.upperPositionLimit[j]) {
                result.reason = "full state outside joint limits"; return false;
            }
        }
        if (!algo.isFullQValid(algo.toEigenConfig(full))) {
            result.reason = "self_collision"; return false;
        }
        return true;
    }

    bool endpoints(const Q& goal, Q& start, RouteResult& result) const {
        if (!algo.extractSingleArmJoints(left, reference, start)) {
            result.reason = "invalid full start"; return false;
        }
        Q inactive;
        if (!algo.extractSingleArmJoints(!left, reference, inactive) || inactive.size() != dof) {
            result.reason = "invalid inactive arm"; return false;
        }
        motion::JointVector fixed_arm;
        std::copy(inactive.begin(), inactive.end(), fixed_arm.begin());
        if (!motion::passesCcsJoint67Constraint(fixed_arm, sdk_limits[left ? 1 : 0].wrist)) {
            result.reason = "inactive arm violates CCS wrist limits"; return false;
        }
        Q full;
        if (!valid(start, result, full) || !valid(goal, result, full)) {
            result.first_invalid_full = full;
            return false;
        }
        return true;
    }

    RouteResult validateCommands(Path commands, const Q& start, const Q& goal) const {
        RouteResult result;
        if (commands.empty() || maxDelta(commands.front(), start) > 1e-9 ||
            maxDelta(commands.back(), goal) > 1e-9) {
            result.reason = "retimed endpoints differ"; return result;
        }
        // Remove only floating point endpoint roundoff, then recheck all
        // derivatives and the exact published values including both endpoints.
        commands.front() = start;
        commands.back() = goal;
        if (!motion::validateCommandDerivatives(commands, sample_period, limits.velocity,
                limits.acceleration, limits.jerk, result.reason)) return result;
        Path verified;
        verified.reserve(commands.size());
        for (std::size_t i = 0; i < commands.size(); ++i) {
            const Q& end = commands[i];
            const Q& begin = commands[i ? i - 1 : 0];
            const auto divisions = i ? std::max(2, static_cast<int>(
                std::ceil(maxDelta(begin, end) / max_command_edge))) : 1;
            for (int k = 1; k <= divisions; ++k) {
                Q full;
                const Q q = k == divisions ? end : interpolate(begin, end, double(k)/divisions);
                if (!valid(q, result, full)) {
                    result.first_invalid = i;
                    result.first_invalid_full = std::move(full);
                    return result;
                }
                if (k == divisions) verified.push_back(std::move(full));
            }
            double sum = 0;
            for (std::size_t j = 0; j < dof; ++j) sum += std::pow(end[j] - begin[j], 2);
            result.length += std::sqrt(sum);
        }
        if (stopped()) { result.reason = "stopped"; return result; }
        result.samples = std::move(verified);
        result.ok = true;
        result.reason = "ok";
        return result;
    }
};

// OMPL's global seed is process-wide. Seed only the instances owned by this worker.
class LocalSampler : public ob::RealVectorStateSampler {
public:
    LocalSampler(const ob::StateSpace* space, unsigned seed) : RealVectorStateSampler(space) {
        rng_.setLocalSeed(seed);
    }
};
class LocalRrt : public og::RRTConnect {
public:
    LocalRrt(const ob::SpaceInformationPtr& si, unsigned seed) : RRTConnect(si) {
        rng_.setLocalSeed(seed);
        setNearestNeighbors<ompl::NearestNeighborsLinear>();
    }
};
}  // namespace

void loadRouteLimits(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open CCS file: " + path);
    std::array<ArmLimits, 2> parsed;
    for (auto& arm : parsed) {
        readRow(file, 4);
        for (std::size_t j = 0; j < dof; ++j) {
            const auto row = readRow(file, 18);
            if (row[4] >= row[5] || row[6] <= 0 || row[7] <= 0)
                throw std::runtime_error("invalid CCS bounds or rates");
            arm.lower.push_back(row[4] * motion::kDegreesToRadians);
            arm.upper.push_back(row[5] * motion::kDegreesToRadians);
            arm.velocity.push_back(row[6] * motion::kDegreesToRadians * speed_scale);
            arm.acceleration.push_back(row[7] * motion::kDegreesToRadians * speed_scale);
            arm.jerk.push_back(5 * arm.acceleration.back());
        }
        readRow(file, 4);  // flange DH
        for (auto& coefficients : arm.wrist) {
            const auto row = readRow(file, 3);
            std::copy(row.begin(), row.end(), coefficients.begin());
        }
    }
    sdk_limits = std::move(parsed);
    limits_loaded = true;
}

void configureRouteModel(MiracleMAlgo& algo) {
    if (!limits_loaded) throw std::logic_error("missing CCS limits");
    motion_control_pkg::wbc::PositionLimitOverrides effective;
    for (int arm = 0; arm < 2; ++arm) {
        const auto& limits = sdk_limits[arm];  // Match DualArmModule SDK initialization.
        for (std::size_t j = 0; j < dof; ++j) {
            const auto name = "Joint" + std::to_string(j + 1) + (arm == 0 ? "_L" : "_R");
            effective[name] = {limits.lower[j], limits.upper[j]};
        }
    }
    algo.setSdkArmPositionLimits(effective);
    algo.setCollisionCheckMode(1);
}

RouteResult directRoute(MiracleMAlgo& algo, bool left, const Q& start_full, const Q& goal,
                        const Stop& stop) {
    const Scene scene{algo, left, start_full, modelLimits(algo, left), stop};
    RouteResult result;
    Q start;
    if (!scene.endpoints(goal, start, result)) return result;
    Path commands;
    const Q zero(dof, 0.0);
    if (!algo.ruckigPlan(sample_period, scene.limits.velocity, scene.limits.acceleration,
            scene.limits.jerk, start, zero, zero, goal, commands)) {
        result.reason = "Ruckig failed"; return result;
    }
    return scene.validateCommands(std::move(commands), start, goal);
}

RouteResult detourRoute(MiracleMAlgo& algo, bool left, const Q& start_full, const Q& goal,
                        unsigned seed, const Stop& stop) {
    const Scene scene{algo, left, start_full, modelLimits(algo, left), stop};
    RouteResult result;
    Q start;
    if (!scene.endpoints(goal, start, result)) return result;
    const auto space = std::make_shared<ob::RealVectorStateSpace>(dof);
    ob::RealVectorBounds bounds(dof);
    bounds.low = scene.limits.lower;
    bounds.high = scene.limits.upper;
    space->setBounds(bounds);
    space->setStateSamplerAllocator([seed](const ob::StateSpace* s) {
        return std::make_shared<LocalSampler>(s, seed);
    });
    og::SimpleSetup setup(space);
    setup.setStateValidityChecker([&](const ob::State* state) {
        const auto* values = state->as<ob::RealVectorStateSpace::StateType>()->values;
        Q full;
        return scene.valid(Q(values, values + dof), result, full);
    });
    const auto si = setup.getSpaceInformation();
    si->setStateValidityCheckingResolution(0.045 / space->getMaximumExtent());
    const auto planner = std::make_shared<LocalRrt>(si, seed);
    planner->setRange(0.6);
    setup.setPlanner(planner);
    ob::ScopedState<> a(space), b(space);
    for (std::size_t j = 0; j < dof; ++j) { a[j] = start[j]; b[j] = goal[j]; }
    setup.setStartAndGoalStates(a, b);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    const auto done = [&] { return scene.stopped() || std::chrono::steady_clock::now() >= deadline; };
    if (setup.solve(ob::PlannerTerminationCondition(done)) != ob::PlannerStatus::EXACT_SOLUTION ||
        scene.stopped()) {
        result.reason = scene.stopped() ? "stopped" : "no exact route"; return result;
    }
    const auto& states = setup.getSolutionPath().getStates();
    if (states.size() < 2U) { result.reason = "missing route"; return result; }
    Path waypoints{start};
    // Deterministic furthest-visible shortcuts with the same validator as the tree.
    for (std::size_t i = 0; i + 1 < states.size();) {
        if (scene.stopped()) { result.reason = "stopped"; return result; }
        std::size_t next = states.size() - 1;
        while (next > i + 1 && !si->checkMotion(states[i], states[next])) --next;
        const auto* q = states[next]->as<ob::RealVectorStateSpace::StateType>()->values;
        waypoints.emplace_back(q, q + dof);
        i = next;
    }
    if (maxDelta(waypoints.back(), goal) > 1e-9) {
        result.reason = "wrong route endpoint"; return result;
    }
    Path commands;
    if (!algo.toppraPlan(waypoints, sample_period, scene.limits.velocity,
            scene.limits.acceleration, commands, MiracleMAlgo::ToppraSolverMode::kStableCartesian,
            60.0, scene.limits.jerk)) {
        result.reason = "TOPPRA failed"; return result;
    }
    return scene.validateCommands(std::move(commands), start, goal);
}

bool findCrossingFixture(MiracleMAlgo& algo, bool left, const Q& reference_full,
                         Q& start_full, Q& goal_arm) {
    const Stop stop;
    const Scene scene{algo, left, reference_full, modelLimits(algo, left), stop};
    std::mt19937 generator(23911);
    std::uniform_real_distribution<double> sample(0.05, 0.95);
    Path legal;
    Q reference_arm;
    if (!algo.extractSingleArmJoints(left, reference_full, reference_arm)) return false;
    for (unsigned trial = 0; trial < 500; ++trial) {
        Q arm = reference_arm, full;
        for (std::size_t j = 0; j < 5; ++j)
            arm[j] = scene.limits.lower[j] + sample(generator) *
                (scene.limits.upper[j] - scene.limits.lower[j]);
        RouteResult checked;
        if (!scene.valid(arm, checked, full)) continue;
        for (const auto& prior : legal) {
            for (double t : {0.25, 0.5, 0.75}) {
                Q bad;
                if (scene.valid(interpolate(prior, arm, t), checked, bad) ||
                    checked.reason != "self_collision") continue;
                Q start;
                if (!algo.mergeSingleArmJoints(left, reference_full, prior, start)) return false;
                const auto nominal = directRoute(algo, left, start, arm);
                if (!nominal.ok && nominal.reason == "self_collision" && nominal.first_invalid > 0) {
                    start_full = std::move(start); goal_arm = arm; return true;
                }
                break;
            }
        }
        if (legal.size() < 32) legal.push_back(arm);
    }
    return false;
}
}  // namespace recovery_probe
