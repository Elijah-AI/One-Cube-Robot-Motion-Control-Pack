#pragma once

#include "com_interfaces/action/move_pose.hpp"
#include <algorithm>
#include <cmath>
#include <string>

namespace com_interfaces {
using CoordinationGoal = action::MovePose::Goal;

template<class Request>
bool validateCoordinationMode(const Request& goal, unsigned control_mode, std::string& error) {
  if (goal.coordination_mode == CoordinationGoal::COORDINATION_INDEPENDENT) return true;
  if (goal.coordination_mode != CoordinationGoal::COORDINATION_LEFT_LEADER &&
      goal.coordination_mode != CoordinationGoal::COORDINATION_RIGHT_LEADER) {
    error = "unknown MovePose coordination_mode";
    return false;
  }
  if ((goal.arm_id != CoordinationGoal::ARM_BOTH && goal.arm_id != CoordinationGoal::WHOLE_BODY_BOTH) ||
      control_mode != CoordinationGoal::CONTROL_POSITION ||
      goal.synchronization_mode != CoordinationGoal::SYNC_START_AND_FINISH ||
      goal.use_force_control || goal.keep_grasp_rigid || goal.keep_tcp_level ||
      goal.enable_move_line || !goal.via_poses.empty() || goal.timeout_ms <= 0) {
    error = "leader/follower requires synchronized dual-arm position MoveP (arm_id=2/7), a positive timeout, "
            "and no via poses, force control, keep_tcp_level or keep_grasp_rigid";
    return false;
  }
  if (!std::isfinite(goal.speed) || goal.speed <= 0 || goal.speed > 1 ||
      !std::isfinite(goal.acceleration_scale) || goal.acceleration_scale < 0 || goal.acceleration_scale > 1 ||
      !std::isfinite(goal.jerk_scale) || goal.jerk_scale < 0 || goal.jerk_scale > 1 ||
      (goal.arm_id == CoordinationGoal::WHOLE_BODY_BOTH && (goal.acceleration_scale != 0 || goal.jerk_scale != 0)) ||
      !goal.hand_action_type.empty()) {
    error = "invalid coordinated MoveP speed, acceleration/jerk scales or tool action";
    return false;
  }
  return true;
}

inline bool hasTcpTarget(const CoordinationGoal& goal, bool left) {
  // An omitted target is meaningful only for the follower of a coordinated pair.
  const auto follower_mode = left ? CoordinationGoal::COORDINATION_RIGHT_LEADER :
                                    CoordinationGoal::COORDINATION_LEFT_LEADER;
  return goal.coordination_mode != follower_mode ||
         !(left ? goal.left_target_pose : goal.right_target_pose).header.frame_id.empty();
}

inline bool validateCoordinationGoal(const CoordinationGoal& goal, std::string& error) {
  if (!validateCoordinationMode(goal, goal.control_mode, error)) return false;
  if (goal.coordination_mode == CoordinationGoal::COORDINATION_INDEPENDENT) return true;
  for (bool left : {true, false}) {
    const auto& pose = left ? goal.left_target_pose : goal.right_target_pose;
    if (!pose.header.frame_id.empty()) continue;
    const auto& bounds = left ? goal.left_bound_size : goal.right_bound_size;
    if (hasTcpTarget(goal, left) || pose != geometry_msgs::msg::PoseStamped{} ||
        std::any_of(bounds.begin(), bounds.end(), [](float v) { return v != 0; })) {
      error = "each supplied TCP target needs a frame; only the follower may omit its entire pose and offset";
      return false;
    }
  }
  return true;
}
}  // namespace com_interfaces
