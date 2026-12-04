#pragma once

#include "motion_control_pkg/motion/ik_recovery.hpp"
#include "motion_control_pkg/motion/joint_space_control.hpp"
#include <Eigen/Geometry>
#include <optional>

namespace motion_control_pkg::motion {

// The other arm and the base stay at full_start throughout every candidate.
struct SelfCollisionPlan {
    bool left;
    std::vector<double> full_start;
    std::vector<double> joint_goal;  // Empty when primary pose IK failed.
    PositionLimitIntersection position;
    ScaledMotionLimits rates;
    std::array<CcsJoint67Table, 2> wrists;
    std::optional<Eigen::Isometry3d> root_to_end;
    Eigen::Isometry3d end_to_tcp = Eigen::Isometry3d::Identity();
};

Json::Value evaluateSelfCollision(MiracleMAlgo& algo, const Json::Value& request,
                                  const Json::Value& seed, const IkStop& stop);
}  // namespace motion_control_pkg::motion
