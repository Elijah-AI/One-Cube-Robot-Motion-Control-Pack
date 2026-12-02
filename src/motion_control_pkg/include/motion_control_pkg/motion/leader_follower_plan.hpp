#pragma once

#include "motion_control_pkg/execution/dual_arm_completion.hpp"
#include <Eigen/Geometry>
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class MiracleMAlgo;

namespace motion_control_pkg::motion {
// One action owns the measured start, the two calibrated TCPs, and one shared
// Cartesian path coordinate. Goals and returned endpoints use the planning frame.
class LeaderFollowerPlan {
public:
  using Q = std::vector<double>;
  using Poses = std::array<Eigen::Isometry3d, 2>;
  using Targets = std::array<std::optional<Eigen::Isometry3d>, 2>;
  struct TrackingErrors {
    execution::DualArmCompletionGuard::TcpErrors tcp;
    execution::ArmTcpCompletionError relative;
  };
  static std::unique_ptr<LeaderFollowerPlan> create(MiracleMAlgo& model, const Q& start,
      const Poses& tools, const std::string& planning_frame, bool left_leads,
      const Targets& targets, std::string& error);
  ~LeaderFollowerPlan();
  const Poses& targets() const;
  bool waypoints(MiracleMAlgo& model, bool whole_body, bool waist_only,
                 std::vector<Q>& full_path, std::string& error) const;
  // With a supplied progress (0 or 1 at the endpoints), check the exact reference.
  // Otherwise infer a common progress from the measured pair after retiming.
  bool check(const Q& full, std::string& error, std::optional<double> progress = {}) const;
  bool endpointErrors(const Q& full, TrackingErrors& errors, std::string& error) const;
  bool validateTrajectory(const std::vector<Q>& samples, std::string& error) const;
  bool startMonitoring(std::string& error);

private:
  struct Impl;
  explicit LeaderFollowerPlan(std::shared_ptr<Impl> impl);
  std::shared_ptr<Impl> impl_;
  LeaderFollowerPlan(const LeaderFollowerPlan&) = delete;
};
}  // namespace motion_control_pkg::motion
