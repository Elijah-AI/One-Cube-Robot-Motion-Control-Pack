#include "whole_body_hardware_traps.hpp"
#include "com_interfaces/coordination_goal.hpp"
#include "motion_control_pkg/execution/control_period.hpp"
#include "motion_control_pkg/execution/motion_safety.hpp"
#include "motion_control_pkg/kinematics/transform_utils.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using Plan = motion_control_pkg::motion::LeaderFollowerPlan;
using Goal = MovePose::Goal;
using Pose = Eigen::Isometry3d;
using Pair = Plan::Poses;
using Q = Plan::Q;
namespace safety = motion_control_pkg::execution;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

int index(const MiracleMAlgo& model, const std::string& name) {
  const auto& m = model.getModel();
  return m.joints[m.getJointId(name)].idx_q();
}

Pair tcp(MiracleMAlgo& model, const Pair& tools, const Q& q) {
  Pair result;
  for (std::size_t i = 0; i < 2; ++i) {
    Pose flange;
    require(model.getFramePoseAtConfiguration("base_link",
        i == 0 ? "gripper_base_l_link" : "gripper_base_r_link", q, flange), "missing TCP FK");
    result[i] = flange * tools[i];
  }
  return result;
}

double angle(const Pose& a, const Pose& b) {
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle();
}

Pose interpolate(const Pose& start, const Pose& end, double t) {
  Pose pose = Pose::Identity();
  pose.translation() = (1 - t) * start.translation() + t * end.translation();
  pose.linear() = Eigen::Quaterniond(start.linear()).slerp(t, Eigen::Quaterniond(end.linear())).toRotationMatrix();
  return pose;
}

struct Fixture {
  std::shared_ptr<MiracleMAlgo> model;
  Pair tools;
  Q start;
  Pair initial;

  explicit Fixture(const std::string& repo)
    : model(std::make_shared<MiracleMAlgo>(repo + "/src/onecube_robot_description/urdf/onecube_robot_description.urdf",
                                          repo + "/src")) {
    // Offline example from the archived GX12-01 site YAML, in [x,y,z,qx,qy,qz,qw] order.
    // Joint starts below are synthetic, selected inside the support polygon.
    const auto left = motion_control_pkg::kinematics::parseToolTransform(
        {0, .110, .102, .5, -.5, .5, .5}, "left_arm_tool_tf");
    const auto right = motion_control_pkg::kinematics::parseToolTransform(
        {0, -.110, .102, .5, .5, .5, -.5}, "right_arm_tool_tf");
    require(left.success && right.success, "invalid site TCP calibration");
    tools = {left.transform, right.transform};
    require(model->updateChainJointsAngle("left_arm", {.80, -.71, .53, -.95, -.37, -.16, -.34}) == 0 &&
            model->updateChainJointsAngle("right_arm", {-.57, -.86, -.58, -.87, .70, .035, .57}) == 0,
            "cannot set test arm configuration");
    require(model->getFullJointState(start), "cannot read test configuration");
    start[index(*model, "leg_joint1")] = -.35;
    start[index(*model, "leg_joint2")] = .45;
    start[index(*model, "leg_joint3")] = -.10;
    start[index(*model, "body_joint")] = .14;
    initial = tcp(*model, tools, start);
    const double height = std::abs(initial[0].translation().z() - initial[1].translation().z());
    require(height > .02, "fixture does not test unequal TCP heights");
    for (const auto& pose : initial)
      require(pose.rotation()(2, 2) > -std::cos(.10), "fixture must start with tilted tools");
    std::cout << "start height difference_mm=" << 1000 * height << '\n';
  }
};

// Verify the dispatched samples via the model FK and the two input goals.
// Recover time-parameterized progress from a signed displacement along the
// requested leader translation or the stationary leader's relative rotation.
void verifyPath(Fixture& f, const std::string& label, const Path& path,
                std::size_t leader, const Pair& end, bool timed, std::size_t held_legs) {
  require(path.size() >= 3, label + ": missing synchronized interior waypoints");
  const std::size_t follower = 1 - leader;
  const Pose relative0 = f.initial[leader].inverse() * f.initial[follower];
  const Pose relative1 = end[leader].inverse() * end[follower];
  const Eigen::Vector3d delta = end[leader].translation() - f.initial[leader].translation();
  const Eigen::AngleAxisd turn(relative0.rotation().transpose() * relative1.rotation());
  const std::array<std::string, 4> legs{"leg_joint1", "leg_joint2", "leg_joint3", "body_joint"};
  double max_position = 0, max_angle = 0, previous = 0;
  double minimum_margin = std::numeric_limits<double>::infinity();
  auto measure = [&](const Pose& actual, const Pose& expected) {
    const double meters = (actual.translation() - expected.translation()).norm();
    const double radians = angle(actual, expected);
    require(std::isfinite(meters) && std::isfinite(radians), label + ": nonfinite FK");
    max_position = std::max(max_position, meters);
    max_angle = std::max(max_angle, radians);
  };
  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto actual = tcp(*f.model, f.tools, path[i]);
    const auto balance = f.model->evaluateStaticBalance(f.model->toEigenConfig(path[i]));
    require(std::isfinite(balance.margin) && balance.margin >= 0, label + ": COM outside support polygon");
    minimum_margin = std::min(minimum_margin, balance.margin);
    double progress = static_cast<double>(i) / (path.size() - 1);
    if (timed && i != 0 && i + 1 != path.size()) {
      if (delta.norm() > .01) {
        progress = (actual[leader].translation() - f.initial[leader].translation()).dot(delta) / delta.squaredNorm();
      } else {
        require(turn.angle() > .04, label + ": no observable translation or relative rotation");
        const Pose relative = actual[leader].inverse() * actual[follower];
        const Eigen::AngleAxisd observed(relative0.rotation().transpose() * relative.rotation());
        progress = observed.angle() * observed.axis().dot(turn.axis()) / turn.angle();
      }
      progress = std::clamp(progress, 0., 1.);
    }
    require(progress >= previous - .015, label + ": motion reversed along the requested path");
    previous = progress;
    const auto leader_expected = interpolate(f.initial[leader], end[leader], progress);
    const auto relative_expected = interpolate(relative0, relative1, progress);
    measure(actual[leader], leader_expected);
    measure(actual[leader].inverse() * actual[follower], relative_expected);
    measure(actual[follower], leader_expected * relative_expected);
    for (std::size_t j = 0; j < held_legs; ++j) {
      const int k = index(*f.model, legs[j]);
      require(std::abs(path[i][k] - f.start[k]) < 1e-10, label + ": held leg/waist joint moved");
    }
  }
  std::cout << label << " samples=" << path.size() << " max_tcp_or_relative_mm=" << max_position * 1000
            << " max_tcp_or_relative_rad=" << max_angle
            << " min_com_margin_mm=" << minimum_margin * 1000
            << " relative_change_m=" << (relative1.translation() - relative0.translation()).norm()
            << " relative_change_rad=" << angle(relative0, relative1) << '\n';
  require(max_position < .003 && max_angle < .02, label + ": independent FK exceeded tolerance");
}

Path retimeArms(Fixture& f, const Path& full_path) {
  Path arms;
  for (const auto& q : full_path) {
    Q left, right;
    require(f.model->extractSingleArmJoints(true, q, left) && f.model->extractSingleArmJoints(false, q, right),
            "could not extract paired arm waypoints");
    left.insert(left.end(), right.begin(), right.end());
    arms.push_back(std::move(left));
  }
  Path retimed;
  require(f.model->toppraPlan(arms, safety::kDualArmControlPeriodSeconds, Q(14, .6), Q(14, 1.2), retimed,
      MiracleMAlgo::ToppraSolverMode::kStableCartesian, 60., Q(14, 6.)), "14-axis arm TOPPRA failed");
  Q legs;
  require(f.model->extractLegJoints(f.start, legs), "could not extract fixed leg state");
  Path full;
  for (auto& q : retimed) {
    require(q.size() == 14, "incorrect dual-arm command dimension");
    q.insert(q.end(), legs.begin(), legs.end());
    Q sample;
    require(f.model->mergeWholeBodyJoints(f.start, true, true, q, sample), "could not reconstruct arm command");
    full.push_back(std::move(sample));
  }
  return full;
}

void validateCommandPaths(Fixture& f, Plan& moving, const Path& coarse, const Path& retimed) {
  std::string error;
  const bool valid = moving.validateTrajectory(retimed, error);
  require(valid, "production validation of retimed arm commands: " + error);
  require(!moving.validateTrajectory({}, error), "accepted empty trajectory");
  require(!moving.validateTrajectory({f.start, f.start}, error), "accepted a hold for a moving reference");

  // Reuse only checked intervals, walk back to the start and finish at the
  // correct endpoint. Passing each FK sample alone cannot detect this.
  auto reversed = coarse;
  reversed.insert(reversed.end(), coarse.rbegin() + 1, coarse.rend());
  reversed.insert(reversed.end(), coarse.begin() + 1, coarse.end());
  require(!moving.validateTrajectory(reversed, error) && error.find("reverses progress") != std::string::npos,
          "accepted or misclassified an on-path reversal");
  auto off_path = retimed;
  off_path[off_path.size() / 2][index(*f.model, "Joint4_R")] += .10;
  require(!moving.validateTrajectory(off_path, error), "accepted follower departure between valid endpoints");

  auto hold = Plan::create(*f.model, f.start, f.tools, "base_link", true, {f.initial[0], std::nullopt}, error);
  require(static_cast<bool>(hold), error);
  const bool held = hold->validateTrajectory({f.start}, error);
  require(held, "stationary reference must admit a hold: " + error);
  require(!hold->validateTrajectory({f.start, coarse.back(), f.start}, error),
          "stationary reference admitted a rotating follower");
}

void wholeBody(Fixture& f, WholeBodyModule& whole, std::size_t leader,
               const Pair& targets, bool explicit_follower, bool waist_only) {
  auto goal = std::make_shared<Goal>();
  goal->arm_id = Goal::WHOLE_BODY_BOTH;
  goal->coordination_mode = leader == 0 ? Goal::COORDINATION_LEFT_LEADER : Goal::COORDINATION_RIGHT_LEADER;
  goal->speed = .25;
  goal->timeout_ms = 60000;
  goal->enable_collision_check = Goal::COLLISION_SELF;
  goal->whole_body_waist_only = waist_only;
  // Express the inputs in body_link at the measured start. The returned TCP
  // endpoints and the independent check below are in base_link.
  Pose base_body;
  require(f.model->getFramePoseAtConfiguration("base_link", "body_link", f.start, base_body), "body FK");
  for (std::size_t i = 0; i < 2; ++i) {
    if (i != leader && !explicit_follower) continue;
    auto& target = i == 0 ? goal->left_target_pose : goal->right_target_pose;
    target.header.frame_id = "body_link";
    target.pose = motion_control_pkg::kinematics::isometryToPose(base_body.inverse() * targets[i]);
  }
  Path left, right, legs, full;
  std::string error;
  std::optional<Pose> lt, rt;
  std::unique_ptr<Plan> monitor;
  const bool planned = whole.plan_trajectory(goal, f.start, left, right, legs, error, lt, rt, nullptr, &monitor);
  require(planned, "coordinated WBC planning failed: " + error);
  require(monitor && lt && rt && lt->isApprox(targets[0], 1e-10) && rt->isApprox(targets[1], 1e-10),
          "returned endpoints do not match calibrated TCP endpoints");
  require(left.size() == right.size() && left.size() == legs.size(), "WBC sample count differs across groups");
  for (std::size_t i = 0; i < legs.size(); ++i) {
    auto active = left[i];
    active.insert(active.end(), right[i].begin(), right[i].end());
    active.insert(active.end(), legs[i].begin(), legs[i].end());
    Q q;
    require(f.model->mergeWholeBodyJoints(f.start, true, true, active, q), "invalid WBC path layout");
    full.push_back(std::move(q));
  }
  verifyPath(f, leader == 0 ? "WBC left leader, changing grasp" : "WBC right leader, fixed grasp",
             full, leader, targets, true, waist_only ? 3 : 0);
  if (!explicit_follower) return;
  // The variable two-goal relation must fail the rigid-object route even
  // though the same tilted, asymmetric gripper start is valid there.
  goal->coordination_mode = Goal::COORDINATION_INDEPENDENT;
  goal->keep_grasp_rigid = true;
  goal->left_target_pose.header.frame_id = goal->right_target_pose.header.frame_id = "base_link";
  goal->left_target_pose.pose = motion_control_pkg::kinematics::isometryToPose(targets[0]);
  goal->right_target_pose.pose = motion_control_pkg::kinematics::isometryToPose(targets[1]);
  require(!whole.plan_trajectory(goal, f.start, left, right, legs, error, lt, rt) &&
          error.find("rigid grasp target") != std::string::npos && left.empty() && right.empty() && legs.empty(),
          "rigid gripper motion admitted an altered relative goal or exposed a partial path");
}

void measuredConstraint(Fixture& f, Plan& plan, const Path& path) {
  std::string error;
  safety::installMotionSafety(nullptr);
  require(!plan.startMonitoring(error), "registered without measured arm and leg feedback");
  auto monitor = std::make_shared<safety::MotionSafety>();
  safety::installMotionSafety(monitor);
  Q measured = path.back();  // On the reference, but too far from its start.
  std::uint64_t seq = 0;
  for (const auto channel : {safety::kLeftSafety, safety::kRightSafety, safety::kLegSafety}) {
    std::vector<std::string> names;
    if (channel == safety::kLegSafety) names = {"leg_joint1", "leg_joint2", "leg_joint3", "body_joint"};
    else for (int j = 1; j <= 7; ++j) names.push_back("Joint" + std::to_string(j) +
        (channel == safety::kLeftSafety ? "_L" : "_R"));
    std::vector<safety::SafetyJoint> joints;
    std::vector<int> indices;
    for (const auto& name : names) {
      const auto k = index(*f.model, name);
      const auto& model = f.model->getModel();
      joints.push_back({name, model.lowerPositionLimit[k], model.upperPositionLimit[k], 2.0});
      indices.push_back(k);
    }
    monitor->addChannel(channel, joints, [&, indices](safety::SafetySample& sample, std::string&) {
      for (const auto k : indices) sample.position.push_back(measured[k]);
      sample.velocity.assign(indices.size(), 0.);
      sample.sequence = ++seq;
      sample.acquired = safety::SafetyClock::now();
      return true;
    });
    if (channel == safety::kRightSafety) {
      monitor->poll();
      require(!plan.startMonitoring(error), "registered with measured arms but missing lower-body feedback");
    }
  }
  require(!plan.startMonitoring(error), "registered before receiving the first lower-body sample");
  monitor->poll();
  require(!plan.startMonitoring(error), "accepted measured start already at the final goal");
  measured = path.front();
  monitor->poll();
  const bool registered = plan.startMonitoring(error);
  require(registered, error);
  measured = path[path.size() / 2];
  monitor->poll();
  require(!monitor->latched(), "on-path feedback unexpectedly faulted");
  measured[index(*f.model, "Joint4_R")] += .10;
  monitor->poll();
  require(monitor->latched() && monitor->status().find("measured path constraint") != std::string::npos,
          "off-path follower did not latch the measured path constraint");
  require(!monitor->command(safety::kArmSafety, error), "latched follower error allowed arm commands");
  safety::installMotionSafety(nullptr);
}
}

int main(int argc, char** argv) try {
  require(argc == 2, "expected GX12-01 repository");
  rclcpp::init(0, nullptr);
  Fixture f(argv[1]);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("wbc_static_com_enabled", true),
      rclcpp::Parameter("wbc_stationary_horizontal_contact_confirmed", true),
      rclcpp::Parameter("wbc_dynamic_zmp_enabled", false),
      rclcpp::Parameter("wbc_support_inset_m", 0.0),
      rclcpp::Parameter("wbc_steering_uncertainty_margin_enabled", false),
      rclcpp::Parameter("wbc_com_weight", .01)});
  auto node = std::make_shared<rclcpp::Node>("leader_follower_offline_planning", options);
  WholeBodyModule whole(node, f.model, nullptr, nullptr, "base_link", f.tools[0], f.tools[1]);
  Pair variable = f.initial;
  variable[0].translation() += Eigen::Vector3d(.018, -.015, .023);
  variable[0].linear() = Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitZ()) * variable[0].rotation();
  variable[1].translation() += Eigen::Vector3d(-.013, .019, -.016);
  variable[1].rotate(Eigen::AngleAxisd(-.09, Eigen::Vector3d::UnitY()));
  wholeBody(f, whole, 0, variable, true, false);

  Q waist_turn = f.start;
  waist_turn[index(*f.model, "body_joint")] += .12;
  const Pair fixed = tcp(*f.model, f.tools, waist_turn);
  wholeBody(f, whole, 1, fixed, false, true);

  Pair rotation = f.initial;
  rotation[1].rotate(Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitY()));
  std::string error;
  auto plan = Plan::create(*f.model, f.start, f.tools, "base_link", true, {rotation[0], rotation[1]}, error);
  require(static_cast<bool>(plan), error);
  Path joints;
  const bool planned = plan->waypoints(*f.model, false, false, joints, error);
  require(planned, "arm-only: " + error);
  verifyPath(f, "arm-only stationary leader, rotating follower", joints, 0, rotation, false, 4);
  const auto retimed = retimeArms(f, joints);
  verifyPath(f, "arm-only 14-axis 4ms TOPPRA", retimed, 0, rotation, true, 4);
  validateCommandPaths(f, *plan, joints, retimed);
  measuredConstraint(f, *plan, joints);
  rclcpp::shutdown();
  return 0;
} catch (const std::exception& e) {
  std::cerr << "FAIL " << e.what() << '\n';
  if (rclcpp::ok()) rclcpp::shutdown();
  return 1;
}
