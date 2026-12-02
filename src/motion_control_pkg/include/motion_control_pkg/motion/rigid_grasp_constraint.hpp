#pragma once
#include <Eigen/Geometry>
#include <pinocchio/multibody/model.hpp>
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace motion_control_pkg::motion {
struct RigidGraspOptions {
  bool enabled{false};
  double position_tolerance_m{.001};
  double orientation_tolerance_rad{.005};
};
// The object's origin is the midpoint between the two calibrated TCPs and its
// axes follow the left TCP. Both flanges have fixed offsets in this frame.
class RigidGraspObjectPath {
public:
  using Poses = std::array<Eigen::Isometry3d, 2>;
  RigidGraspObjectPath(const Poses& start_ends, const Poses& goal_ends, const Poses& tools);
  Poses modelEndsAt(double progress) const;
  bool checkObjectLine(const Poses& measured_tcps, std::string& error) const;
private:
  Eigen::Isometry3d start_, goal_;
  Poses object_to_end_;
};
// Hold the measured left_T_right, signed TCP height difference and object
// inclination. Common translation and rotation about the base vertical are free.
class RigidGraspConstraint {
public:
  using Q=std::vector<double>;
  using Path=std::vector<Q>;
  RigidGraspConstraint(const pinocchio::Model&, Q reference,
      const Eigen::Isometry3d& left_tool, const Eigen::Isometry3d& right_tool,
      RigidGraspOptions options);
  ~RigidGraspConstraint();
  bool initialize(std::string& error);
  bool check(const Q&, std::string& error);
  bool checkTargets(const Eigen::Isometry3d& left, const Eigen::Isometry3d& right,
                    std::string& error) const;
  bool projectPath(Path&, const Path& pinned, std::string& error);
  // Prescribed leg path: preserve every non-arm coordinate, solve both arms
  // including the final grasp pose, and leave the input unchanged on failure.
  bool compensateLegPath(Path&, std::string& error);
  bool validatePath(const Path&, std::string& error);
  bool checkMeasured(const std::vector<std::string>&, const Q&, std::string& error);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
