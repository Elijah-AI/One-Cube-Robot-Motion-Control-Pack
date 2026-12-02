#pragma once

#include <pinocchio/algorithm/frames.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace motion_control_pkg::motion {
using TcpPair = std::array<Eigen::Isometry3d, 2>;

// Private FK workspace for one action. Both planning and feedback use the
// calibrated TCPs and the same named revolute ancestors.
struct DualTcpKinematics {
  using Q = std::vector<double>;
  static bool isPose(const Eigen::Isometry3d& pose) {
    const auto rotation = pose.rotation();
    return pose.matrix().allFinite() &&
        (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-8) &&
        std::abs(rotation.determinant() - 1.0) < 1e-8;
  }
  pinocchio::Model model;
  pinocchio::Data data;
  std::mutex data_mutex;
  Q reference;
  TcpPair tools;
  std::array<pinocchio::FrameIndex, 2> frames{};
  std::vector<int> arms;
  std::map<std::string, int> required;
  double reach{0};
  std::string setup_error;
  DualTcpKinematics(const pinocchio::Model& robot, Q start, const TcpPair& calibration)
    : model(robot), data(model), reference(std::move(start)), tools(calibration) {
    if (!model.existFrame("base_link") || model.frames[model.getFrameId("base_link")].parentJoint != 0) {
      setup_error = "TCP pair requires a fixed base_link";
      return;
    }
    for (std::size_t side = 0; side < frames.size(); ++side) {
      const std::string frame_name = side == 0 ? "gripper_base_l_link" : "gripper_base_r_link";
      if (!model.existFrame(frame_name) || !isPose(tools[side])) {
        setup_error = "invalid calibrated tool TCP";
        return;
      }
      frames[side] = model.getFrameId(frame_name);
      const auto& frame = model.frames[frames[side]];
      double length = tools[side].translation().norm() + frame.placement.translation().norm();
      for (auto joint = frame.parentJoint; joint != 0; joint = model.parents[joint]) {
        if (model.joints[joint].nq() != 1 || model.joints[joint].shortname().find("JointModelR") != 0) {
          setup_error = "TCP pair requires scalar revolute ancestors";
          return;
        }
        required.emplace(model.names[joint], model.joints[joint].idx_q());
        length += model.jointPlacements[joint].translation().norm();
      }
      reach = std::max(reach, length);
      for (int j = 1; j <= 7; ++j) {
        const auto name = "Joint" + std::to_string(j) + (side == 0 ? "_L" : "_R");
        if (!model.existJointName(name)) {
          setup_error = "TCP pair missing joint " + name;
          return;
        }
        arms.push_back(model.joints[model.getJointId(name)].idx_q());
      }
    }
  }
  bool configuration(const Q& q, std::string& error) const {
    if (q.size() != static_cast<std::size_t>(model.nq)) {
      error = "TCP pair configuration size mismatch";
      return false;
    }
    for (std::size_t j = 0; j < q.size(); ++j) {
      if (!std::isfinite(q[j]) || q[j] < model.lowerPositionLimit[j] - 1e-8 ||
          q[j] > model.upperPositionLimit[j] + 1e-8) {
        error = "TCP pair configuration violates URDF limits";
        return false;
      }
    }
    return true;
  }
  TcpPair poses(const Q& q) {
    std::lock_guard<std::mutex> lock(data_mutex);
    pinocchio::framesForwardKinematics(model, data, Eigen::Map<const Eigen::VectorXd>(q.data(), q.size()));
    TcpPair result;
    for (std::size_t side = 0; side < frames.size(); ++side) {
      const auto& end = data.oMf[frames[side]];
      Eigen::Isometry3d root_to_end = Eigen::Isometry3d::Identity();
      root_to_end.linear() = end.rotation();
      root_to_end.translation() = end.translation();
      result[side] = root_to_end * tools[side];
    }
    return result;
  }
  bool measuredConfiguration(const std::vector<std::string>& names, const Q& values,
                             Q& q, std::string& error) const {
    if (names.size() != values.size()) { error = "TCP pair measured layout mismatch"; return false; }
    std::map<std::string, double> measured;
    for (std::size_t j = 0; j < names.size(); ++j) {
      if (!std::isfinite(values[j]) || !measured.emplace(names[j], values[j]).second) {
        error = "invalid or duplicate TCP pair feedback"; return false;
      }
    }
    q = reference;
    for (const auto& [name, index] : required) {
      const auto it = measured.find(name);
      if (it == measured.end()) { error = "missing TCP pair feedback " + name; return false; }
      q[index] = it->second;
    }
    return true;
  }
};
}  // namespace motion_control_pkg::motion
