#pragma once

#include <Eigen/Geometry>
#include <vector>

class MiracleMAlgo;

namespace recovery_probe {

// Replay a collision-producing primary IK from the experiment's left-arm start.
// target_end remains the original requested world-to-flange pose throughout recovery.
bool findCollidingPoseGoal(MiracleMAlgo& algo, bool left,
                          const std::vector<double>& start_full,
                          std::vector<double>& colliding_goal_full,
                          Eigen::Isometry3d& target_end);

// Legal first IK solution whose direct joint path crosses the robot. The
// caller runs two seeded fixed-endpoint routes before changing IK branch.
bool buildRetryPoseFixture(MiracleMAlgo& algo, const std::vector<double>& reference,
                           std::vector<double>& start, std::vector<double>& primary,
                           Eigen::Isometry3d& target_end);

// One deterministic alternate seed per call. No nested process pool or access
// to the known pose-generating joints. The caller must validate the whole route.
bool solveAlternativePose(MiracleMAlgo& algo, bool left,
                          const std::vector<double>& start_full,
                          const std::vector<double>& original_goal_full,
                          unsigned attempt, std::vector<double>& seed_arm,
                          std::vector<double>& alternative_full,
                          double& position_error_m, double& orientation_error_rad,
                          const Eigen::Isometry3d& target_end);

}  // namespace recovery_probe
