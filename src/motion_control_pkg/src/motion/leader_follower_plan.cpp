#include "motion_control_pkg/motion/leader_follower_plan.hpp"
#include "dual_tcp_kinematics.hpp"
#include "motion_control_pkg/miracle_m_algo.hpp"
#include "motion_control_pkg/motion/cartesian_line_sampling.hpp"
#include "motion_control_pkg/motion/ik_recovery.hpp"
#include "motion_control_pkg/execution/joint_completion.hpp"
#include "motion_control_pkg/execution/motion_safety.hpp"

namespace motion_control_pkg::motion {
namespace {
using execution::kGoalRotationToleranceRad;
using execution::kGoalTranslationToleranceM;
double rotationDistance(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return Eigen::Quaterniond(a.linear()).angularDistance(Eigen::Quaterniond(b.linear()));
}
execution::ArmTcpCompletionError poseError(const Eigen::Isometry3d& actual, const Eigen::Isometry3d& expected) {
  return {(actual.translation() - expected.translation()).norm(), rotationDistance(actual, expected)};
}
bool withinTolerance(const execution::ArmTcpCompletionError& deviation, const char* name, std::string& error) {
  if (deviation.reached()) return true;
  error = std::string("leader/follower ") + name + " error: " +
          std::to_string(deviation.translation_m) + " m, " + std::to_string(deviation.rotation_rad) + " rad";
  return false;
}
}

struct LeaderFollowerPlan::Impl {
  DualTcpKinematics fk;
  std::size_t leader, follower;
  // Coordinates are [root_T_leader, leader_T_follower].
  Poses begin, end, planning_targets;
  std::size_t progress_coordinate{};
  bool rotational_progress{};
  double progress_span{};  // length of the dominant coordinate in tolerance units
  std::shared_ptr<execution::MotionSafety> safety;
  std::uint64_t monitor_id{};

  Impl(const pinocchio::Model& model, const Q& start, const Poses& tools, bool left_leads)
    : fk(model, start, tools), leader(left_leads ? 0 : 1), follower(1 - leader) {}

  Poses coordinates(const Poses& tcp) const {
    return {tcp[leader], tcp[leader].inverse() * tcp[follower]};
  }
  Poses sample(double s) const {
    Poses tcp;
    tcp[leader] = interpolateCartesianLine(begin[0], end[0], s);
    tcp[follower] = tcp[leader] * interpolateCartesianLine(begin[1], end[1], s);
    return tcp;
  }
  void selectProgressCoordinate() {
    // Select the best-conditioned observable in tolerance units. A stationary
    // leader, pure rotations and very small translations must all be usable.
    for (std::size_t i = 0; i < 2; ++i) {
      const double linear_span = (end[i].translation() - begin[i].translation()).norm() / kGoalTranslationToleranceM;
      if (linear_span > progress_span) {
        progress_coordinate = i;
        rotational_progress = false;
        progress_span = linear_span;
      }
      const double angular_span = rotationDistance(begin[i], end[i]) / kGoalRotationToleranceRad;
      if (angular_span > progress_span) {
        progress_coordinate = i;
        rotational_progress = true;
        progress_span = angular_span;
      }
    }
  }
  double progress(const Poses& actual) const {
    if (progress_span < 1e-9) return 0;
    const auto i = progress_coordinate;
    double s;
    if (rotational_progress) {
      s = rotationDistance(begin[i], actual[i]) / (progress_span * kGoalRotationToleranceRad);
    } else {
      const Eigen::Vector3d delta = end[i].translation() - begin[i].translation();
      s = (actual[i].translation() - begin[i].translation()).dot(delta) / delta.squaredNorm();
    }
    return std::clamp(s, 0.0, 1.0);
  }
  bool measure(const Q& q, std::optional<double> s, TrackingErrors& deviations,
               std::string& error, double* observed_progress = nullptr) {
    if (!fk.configuration(q, error)) return false;
    const Poses tcp = fk.poses(q);
    const auto actual = coordinates(tcp);
    const double phase = s ? *s : progress(actual);
    if (observed_progress) *observed_progress = phase;
    const auto leader_target = interpolateCartesianLine(begin[0], end[0], phase);
    const auto relative_target = interpolateCartesianLine(begin[1], end[1], phase);
    deviations.tcp[leader] = poseError(tcp[leader], leader_target);
    deviations.relative = poseError(actual[1], relative_target);
    deviations.tcp[follower] = poseError(tcp[follower], leader_target * relative_target);
    return true;
  }
  bool check(const Q& q, std::optional<double> s, std::string& error, double* observed_progress = nullptr) {
    TrackingErrors deviations;
    return measure(q, s, deviations, error, observed_progress) &&
           withinTolerance(deviations.tcp[leader], "leader TCP", error) &&
           withinTolerance(deviations.relative, "relative TCP", error) &&
           withinTolerance(deviations.tcp[follower], "follower TCP", error);
  }
};

LeaderFollowerPlan::LeaderFollowerPlan(std::shared_ptr<Impl> impl) : impl_(std::move(impl)) {}
LeaderFollowerPlan::~LeaderFollowerPlan() {
  if (impl_->monitor_id) impl_->safety->removeStateConstraint(impl_->monitor_id);
}
const LeaderFollowerPlan::Poses& LeaderFollowerPlan::targets() const { return impl_->planning_targets; }

std::unique_ptr<LeaderFollowerPlan> LeaderFollowerPlan::create(MiracleMAlgo& model, const Q& start,
    const Poses& tools, const std::string& planning_frame, bool left_leads,
    const Targets& targets, std::string& error) {
  auto p = std::make_shared<Impl>(model.getModel(), start, tools, left_leads);
  if (!p->fk.setup_error.empty()) { error = p->fk.setup_error; return {}; }
  if (!p->fk.configuration(start, error)) return {};
  if (!targets[p->leader]) { error = "missing leader TCP target"; return {}; }
  for (const auto& target : targets) {
    if (target && !DualTcpKinematics::isPose(*target)) { error = "invalid coordinated TCP target"; return {}; }
  }
  Eigen::Isometry3d root_from_planning;
  if (!model.transformPoseToModelRoot(planning_frame, start, Eigen::Isometry3d::Identity(), root_from_planning)) {
    error = "cannot transform coordinated TCP targets into the model root"; return {};
  }
  p->begin = p->coordinates(p->fk.poses(start));
  p->end[0] = root_from_planning * *targets[p->leader];
  p->end[1] = p->begin[1];
  if (targets[p->follower])
    p->end[1] = targets[p->leader]->inverse() * *targets[p->follower];
  p->selectProgressCoordinate();
  p->planning_targets[p->leader] = *targets[p->leader];
  p->planning_targets[p->follower] = *targets[p->leader] * p->end[1];
  return std::unique_ptr<LeaderFollowerPlan>(new LeaderFollowerPlan(std::move(p)));
}

bool LeaderFollowerPlan::waypoints(MiracleMAlgo& model, bool whole_body, bool waist_only,
                                   std::vector<Q>& full_path, std::string& error) const {
  const auto& p = *impl_;
  std::size_t segments = 2;  // include an interior sample for the common spline
  for (std::size_t i = 0; i < 2; ++i) {
    const auto count = computeCartesianLineSegmentCount(p.begin[i], p.end[i],
        kCartesianIkTranslationStepMeters, kCartesianIkRotationStepRadians);
    if (!count.valid) { error = count.error_message; return false; }
    segments = std::max(segments, count.segments);
  }
  IkRecoverySuppressionScope continuation;
  IkSingleSeedScope local_seed;
  std::vector<Q> path{p.fk.reference};
  for (std::size_t i = 1; i <= segments; ++i) {
    if (ikPlanningStopped()) { error = "leader/follower planning interrupted"; return false; }
    const double s = static_cast<double>(i) / segments;
    const auto tcp = p.sample(s);
    const Eigen::Isometry3d left = tcp[0] * p.fk.tools[0].inverse();
    const Eigen::Isometry3d right = tcp[1] * p.fk.tools[1].inverse();
    const auto& seed = path.back();
    Q next = seed;
    bool solved;
    if (whole_body) {
      Eigen::VectorXd solution;
      solved = model.solveWholeBodyIK(model.toEigenConfig(seed), left, right, solution,
          {0.8, 0.0725, 0.0725, 3.0}, 0.0, 10.0, 0U, false, waist_only, true);
      if (solved) next.assign(solution.data(), solution.data() + solution.size());
    } else {
      Q arms;
      solved = model.solveDualArmCartesianIk(seed, left, right, arms);
      if (solved) {
        for (std::size_t j = 0; j < p.fk.arms.size(); ++j) next[p.fk.arms[j]] = arms.at(j);
      }
    }
    if (!solved) { error = "leader/follower IK failed at waypoint " + std::to_string(i); return false; }
    if (!check(next, error, s)) return false;
    path.push_back(std::move(next));
  }
  full_path = std::move(path);
  return true;
}

bool LeaderFollowerPlan::check(const Q& full, std::string& error, std::optional<double> progress) const {
  return impl_->check(full, progress, error);
}
bool LeaderFollowerPlan::endpointErrors(const Q& full, TrackingErrors& errors, std::string& error) const {
  return impl_->measure(full, 1.0, errors, error);
}
bool LeaderFollowerPlan::validateTrajectory(const std::vector<Q>& samples, std::string& error) const {
  if (samples.empty()) { error = "empty leader/follower trajectory"; return false; }
  if (!check(samples.front(), error, 0)) return false;
  double furthest = 0;
  const auto ordered = [&](const Q& q) {
    double s;
    if (!impl_->check(q, {}, error, &s)) return false;
    if ((furthest - s) * impl_->progress_span > 1.0) {
      error = "retimed leader/follower trajectory reverses progress"; return false;
    }
    furthest = std::max(furthest, s);
    return true;
  };
  Q midpoint(samples.front().size());
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (ikPlanningStopped()) { error = "leader/follower validation interrupted"; return false; }
    if (samples[i].size() != midpoint.size()) { error = "invalid coordinated sample size"; return false; }
    for (std::size_t j = 0; j < midpoint.size(); ++j)
      midpoint[j] = .5 * (samples[i - 1][j] + samples[i][j]);
    if (!ordered(midpoint) || !ordered(samples[i])) {
      error += " at command interval " + std::to_string(i);
      return false;
    }
  }
  return check(samples.back(), error, 1);
}
bool LeaderFollowerPlan::startMonitoring(std::string& error) {
  if (impl_->monitor_id) { error = "leader/follower monitor already active"; return false; }
  impl_->safety = execution::motionSafety();
  if (!impl_->safety) { error = "leader/follower requires measured arm and lower-body feedback"; return false; }
  impl_->monitor_id = impl_->safety->addStateConstraint(execution::kArmSafety | execution::kLegSafety,
      [p = impl_, first = true](const auto& names, const auto& positions, std::string& detail) mutable {
        Q q;
        if (!p->fk.measuredConfiguration(names, positions, q, detail)) return false;
        const bool ok = p->check(q, first ? std::optional<double>(0) : std::nullopt, detail);
        first = false;
        return ok;
      }, error);
  return impl_->monitor_id != 0;
}
}  // namespace motion_control_pkg::motion
