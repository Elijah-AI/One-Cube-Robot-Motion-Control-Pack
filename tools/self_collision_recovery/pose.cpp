#include "pose.hpp"

#include "motion_control_pkg/miracle_m_algo.hpp"
#include "motion_control_pkg/motion/ik_recovery.hpp"
#include "motion_control_pkg/motion/ik_seed_sampler.hpp"

#include <cmath>
#include <limits>

namespace recovery_probe {
namespace {

namespace motion = motion_control_pkg::motion;
using Q = std::vector<double>;

const char* endFrame(bool left) {
    return left ? "gripper_base_l_link" : "gripper_base_r_link";
}

// Fixed experiment TCPs from launch/config/motion_control_config.yaml.
Eigen::Isometry3d toolTransform(bool left) {
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation().z() = left ? 0.159 : 0.2205;
    return result;
}

bool matchesPose(MiracleMAlgo& algo, bool left, const Q& full,
                 const Eigen::Isometry3d& target_end, double& position, double& orientation) {
    Eigen::Isometry3d actual_end;
    if (!algo.getFramePoseAtConfiguration("base_link", endFrame(left), full, actual_end)) {
        return false;
    }
    const Eigen::Isometry3d tool = toolTransform(left);
    const Eigen::Isometry3d actual_tcp = actual_end * tool;
    const Eigen::Isometry3d target_tcp = target_end * tool;
    position = (actual_tcp.translation() - target_tcp.translation()).norm();
    orientation = Eigen::AngleAxisd(actual_tcp.linear().transpose() * target_tcp.linear()).angle();
    return position <= 0.0001 && orientation <= 0.0001;
}

bool jointBoundsValid(MiracleMAlgo& algo, const Q& q) {
    const auto& model = algo.getModel();
    if (q.size() != static_cast<std::size_t>(model.nq)) return false;
    for (int i = 0; i < model.nq; ++i) {
        if (!std::isfinite(q[i]) || q[i] < model.lowerPositionLimit[i] ||
            q[i] > model.upperPositionLimit[i]) return false;
    }
    return true;
}

}  // namespace

bool findCollidingPoseGoal(MiracleMAlgo& algo, bool left, const Q& start_full,
                          Q& colliding_goal_full, Eigen::Isometry3d& target_end) {
    colliding_goal_full.clear();
    if (!left || !algo.isFullQValid(algo.toEigenConfig(start_full))) return false;

    // Replay a synthetic target found by deterministic random legal-joint sampling.
    // The alternate IK search receives only the resulting pose and failed configuration.
    const Q pose_source{-2.6064961649214071, -1.4501783043842553, -1.9368357635493476,
                         0.57869382936509606, 1.8850442807121954, -0.58875065563678897,
                         0.28049308335114742};
    Q source_full, primary_arm, primary_full;
    motion::IkRecoverySuppressionScope suppress_nested_recovery;
    if (!algo.mergeSingleArmJoints(left, start_full, pose_source, source_full) ||
        !algo.isFullQValid(algo.toEigenConfig(source_full)) ||
        !algo.getFramePoseAtConfiguration("base_link", endFrame(left), source_full, target_end) ||
        !algo.solveSingleArmCartesianIk(left, start_full, target_end, primary_arm) ||
        !algo.mergeSingleArmJoints(left, start_full, primary_arm, primary_full) ||
        !jointBoundsValid(algo, primary_full) ||
        !motion::ik_seeds::coupledArmValid(primary_arm, {5, 6}) ||
        algo.isFullQValid(algo.toEigenConfig(primary_full))) return false;
    double position, orientation;
    if (!matchesPose(algo, left, primary_full, target_end, position, orientation)) return false;
    colliding_goal_full = std::move(primary_full);
    return true;
}

bool buildRetryPoseFixture(MiracleMAlgo& algo, const Q& reference, Q& start, Q& primary,
                           Eigen::Isometry3d& target_end) {
    const Q start_arm{-1.7859404315053999, -0.91305612056374552, 1.1648122649857346,
                      -1.5801758271260167, -0.39891001630872625, -0.49893773459183799,
                      -0.11977251957585633};
    const Q pose_source{-1.2239869099074212, -0.25617846855851578, -1.0997461566932962,
                        -1.7927102443002587, 2.5205800480003497, 0.067794602135126114,
                        -0.8848079143401163};
    Q source_full, primary_arm;
    motion::IkRecoverySuppressionScope suppress_nested_recovery;
    if (!algo.mergeSingleArmJoints(true, reference, start_arm, start) ||
        !algo.isFullQValid(algo.toEigenConfig(start)) ||
        !algo.mergeSingleArmJoints(true, start, pose_source, source_full) ||
        !algo.isFullQValid(algo.toEigenConfig(source_full)) ||
        !algo.getFramePoseAtConfiguration("base_link", endFrame(true), source_full, target_end) ||
        !algo.solveSingleArmCartesianIk(true, start, target_end, primary_arm) ||
        !algo.mergeSingleArmJoints(true, start, primary_arm, primary) ||
        !algo.isFullQValid(algo.toEigenConfig(primary))) return false;
    double position, orientation;
    return matchesPose(algo, true, primary, target_end, position, orientation);
}

bool solveAlternativePose(MiracleMAlgo& algo, bool left, const Q& start_full,
                          const Q& original_goal_full, unsigned attempt, Q& seed_arm, Q& alternative_full,
                          double& position_error_m, double& orientation_error_rad,
                          const Eigen::Isometry3d& target_end) {
    seed_arm.clear();
    alternative_full.clear();
    position_error_m = orientation_error_rad = std::numeric_limits<double>::infinity();
    if (attempt >= 256 || !target_end.matrix().allFinite() ||
        !jointBoundsValid(algo, start_full) || !jointBoundsValid(algo, original_goal_full)) return false;

    Q start_arm, primary_arm, merged;
    if (!algo.extractSingleArmJoints(left, start_full, start_arm) ||
        !algo.extractSingleArmJoints(left, original_goal_full, primary_arm) ||
        !algo.mergeSingleArmJoints(left, start_full, primary_arm, merged) ||
        merged != original_goal_full) return false;

    // Alternate each reference pose's near/medium/far schedule. The production
    // sampler excludes the reference itself and deterministically orders the seeds.
    motion::ik_seeds::Request sampling;
    sampling.reference = attempt % 2 == 0 ? primary_arm : start_arm;
    sampling.lower.resize(7);
    sampling.upper.resize(7);
    sampling.active = {0, 1, 2, 3, 4, 5, 6};
    sampling.arms = {{5, 6}};
    if (!motion::ik_seeds::coupledArmValid(sampling.reference, {5, 6}) ||
        !algo.getChainJointsLimt(left ? 0 : 1, sampling.lower, sampling.upper)) return false;
    const auto seeds = motion::ik_seeds::generate(sampling, attempt / 2 + 1);
    if (!seeds.complete) return false;
    seed_arm = seeds.seeds.back().q;

    Q seed_full, result_arm, result_full;
    motion::IkRecoverySuppressionScope suppress_nested_recovery;
    motion::IkSingleSeedScope single_seed_only;
    if (!algo.mergeSingleArmJoints(left, start_full, seed_arm, seed_full) ||
        !algo.solveSingleArmCartesianIk(left, seed_full, target_end, result_arm) ||
        !motion::ik_seeds::coupledArmValid(result_arm, {5, 6}) ||
        !algo.mergeSingleArmJoints(left, start_full, result_arm, result_full) ||
        !algo.isFullQValid(algo.toEigenConfig(result_full))) return false;

    double max_change = 0.0;
    for (std::size_t j = 0; j < result_arm.size(); ++j)
        max_change = std::max(max_change, std::abs(result_arm[j] - primary_arm[j]));
    if (max_change < 0.001 ||
        !matchesPose(algo, left, result_full, target_end, position_error_m, orientation_error_rad)) return false;
    alternative_full = std::move(result_full);
    return true;
}

}  // namespace recovery_probe
