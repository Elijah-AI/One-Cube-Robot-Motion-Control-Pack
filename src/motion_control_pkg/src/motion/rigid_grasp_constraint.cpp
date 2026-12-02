#include "motion_control_pkg/motion/rigid_grasp_constraint.hpp"
#include "dual_tcp_kinematics.hpp"
#include "motion_control_pkg/motion/cartesian_line_sampling.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>

namespace motion_control_pkg::motion {
namespace {
using Q=RigidGraspConstraint::Q;
using Path=RigidGraspConstraint::Path;
double distance(const Q& a,const Q& b) {
  double d=0;for(std::size_t j=0;j<a.size();++j) d=std::max(d,std::abs(a[j]-b[j]));return d;
}
Eigen::Vector3d logRotation(const Eigen::Matrix3d& r) {
  const Eigen::AngleAxisd aa(r);return aa.angle()*aa.axis();
}
double vectorAngle(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  return std::atan2(a.cross(b).norm(), a.dot(b));
}
Eigen::Isometry3d objectFrame(const Eigen::Isometry3d& left, const Eigen::Isometry3d& right) {
  Eigen::Isometry3d frame = left;
  frame.translation() = 0.5 * (left.translation() + right.translation());
  return frame;
}
}
RigidGraspObjectPath::RigidGraspObjectPath(const Poses& start_ends, const Poses& goal_ends, const Poses& tools)
  : start_(objectFrame(start_ends[0] * tools[0], start_ends[1] * tools[1])),
    goal_(objectFrame(goal_ends[0] * tools[0], goal_ends[1] * tools[1])),
    object_to_end_{start_.inverse() * start_ends[0], start_.inverse() * start_ends[1]} {}

RigidGraspObjectPath::Poses RigidGraspObjectPath::modelEndsAt(double progress) const {
  const auto object = interpolateCartesianLine(start_, goal_, progress);
  return {object * object_to_end_[0], object * object_to_end_[1]};
}
bool RigidGraspObjectPath::checkObjectLine(const Poses& tcps, std::string& error) const {
  const auto deviation = evaluateCartesianLineSample(start_, goal_, objectFrame(tcps[0], tcps[1]));
  if (deviation.valid && deviation.position_error_m <= .003 && deviation.orientation_error_rad <= .02) return true;
  error = "rigid object MoveL exceeds 3 mm / 0.02 rad object-frame line tolerance";
  return false;
}
struct RigidGraspConstraint::Impl : DualTcpKinematics {
  Impl(const pinocchio::Model& m, Q q, const Eigen::Isometry3d& l,
       const Eigen::Isometry3d& r, RigidGraspOptions o)
    : DualTcpKinematics(m, std::move(q), {l, r}), options(o) {}
  Eigen::Isometry3d relative=Eigen::Isometry3d::Identity();
  std::array<Eigen::Vector3d,2> local_up;
  double height_difference{0};
  RigidGraspOptions options;
  bool initialized{false};
  // Dimensionless maximum violation; every component has an explicit unit.
  double errorAt(const std::array<Eigen::Isometry3d,2>& p) const {
    const Eigen::Isometry3d rel=p[0].inverse()*p[1];
    const Eigen::Vector3d up=Eigen::Vector3d::UnitZ();
    const double height=p[0].translation().z()-p[1].translation().z();
    return std::max({
      (rel.translation()-relative.translation()).norm()/options.position_tolerance_m,
      logRotation(relative.rotation().transpose()*rel.rotation()).norm()/options.orientation_tolerance_rad,
      std::abs(height-height_difference)/options.position_tolerance_m,
      vectorAngle(p[0].rotation()*local_up[0],up)/options.orientation_tolerance_rad,
      vectorAngle(p[1].rotation()*local_up[1],up)/options.orientation_tolerance_rad});
  }
  bool evaluate(const Q& q,double& violation,std::string& e) {
    if(!initialized) {e="rigid grasp not initialized";return false;}
    if(!configuration(q,e)) return false;
    violation=errorAt(poses(q));
    if(!std::isfinite(violation)||violation>1.) {
      e="rigid grasp initial relative pose / height difference / tilt violation, normalized="+std::to_string(violation);
      return false;
    }
    e.clear();return true;
  }
  bool check(const Q& q,std::string& e) {
    double violation;
    return evaluate(q,violation,e);
  }
  Eigen::Matrix<double,9,1> residual(const TcpPair& p) const {
    const Eigen::Isometry3d rel=p[0].inverse()*p[1];
    Eigen::Matrix<double,9,1> e;
    e.head<3>()=rel.translation()-relative.translation();
    e.segment<3>(3)=.2*logRotation(relative.rotation().transpose()*rel.rotation());
    // Fixed relative pose and gravity in the left grasp frame determine the
    // right TCP tilt and signed contact height difference as well.
    e.tail<3>()=.2*(p[0].rotation()*local_up[0]-Eigen::Vector3d::UnitZ());
    return e;
  }
  bool project(Q& q,std::string& error) {
    // Jointly solve BOTH arms; the lower-body path is immutable. Differencing
    // the full calibrated FK includes the actual rotated/translated tool frames.
    for(int iteration=0;iteration<100;++iteration) {
      const auto p=poses(q);
      const auto e=residual(p);
      // Make at least one correction on a new leg waypoint and leave margin
      // for interpolation and retiming, including near joint limits.
      if(iteration>0 && errorAt(p)<=.5) {error.clear();return true;}
      if(e.norm()<1e-9) return check(q,error);
      Eigen::Matrix<double,9,14> jac;
      constexpr double eps=1e-6;
      for(int j=0;j<14;++j) {Q trial=q;trial[arms[j]]+=eps;jac.col(j)=(residual(poses(trial))-e)/eps;}
      Eigen::Matrix<double,14,1> dq;
      for(int active_set=0;active_set<=14;++active_set) {
        dq=-jac.transpose()*(jac*jac.transpose()+1e-9*Eigen::Matrix<double,9,9>::Identity()).ldlt().solve(e);
        bool blocked=false;
        for(int j=0;j<14;++j) if((q[arms[j]]<=model.lowerPositionLimit[arms[j]]+1e-7&&dq[j]<0)||
                                 (q[arms[j]]>=model.upperPositionLimit[arms[j]]-1e-7&&dq[j]>0)) {
          jac.col(j).setZero();blocked=true;
        }
        if(!blocked) break;
      }
      if(!dq.allFinite()) break;
      if(dq.cwiseAbs().maxCoeff()>.04) dq*=.04/dq.cwiseAbs().maxCoeff();
      bool accepted=false;
      for(double scale=1;scale>=1./256;scale*=.5) {
        Q trial=q;
        for(int j=0;j<14;++j) trial[arms[j]]=std::clamp(q[arms[j]]+scale*dq[j],
          model.lowerPositionLimit[arms[j]],model.upperPositionLimit[arms[j]]);
        if(residual(poses(trial)).norm()<e.norm()) {q=std::move(trial);accepted=true;break;}
      }
      if(!accepted) break;
    }
    if(check(q,error)) return true;
    error="coupled rigid-grasp projection failed; residual="+std::to_string(residual(poses(q)).norm());return false;
  }
  bool edge(const Q& a,const Q& b,double ea,double eb,unsigned depth,std::size_t& budget,std::string& e) {
    if(++budget>2000000) {e="rigid grasp interpolation certificate budget exceeded";return false;}
    double rotation=0;
    for(const auto& joint:required) rotation+=std::abs(a[joint.second]-b[joint.second]);
    // Each TCP translates by at most reach*dq. Their height difference adds
    // both bounds, and left_T_right also rotates their separation (<=2*reach).
    // Each gravity direction turns by at most dq, the relative rotation by 2*dq.
    const double bound=std::max(4*reach*rotation/options.position_tolerance_m,
                                2*rotation/options.orientation_tolerance_rad);
    // At fraction t the error is bounded from both ends by ea+t*bound and
    // eb+(1-t)*bound. Their mean bounds the error everywhere on this edge.
    if(.5*(ea+eb+bound)<=1) return true;
    if(depth==18) {e="rigid grasp interpolation could not be certified";return false;}
    Q mid=a;for(std::size_t j=0;j<a.size();++j) mid[j]=.5*(a[j]+b[j]);
    double em;
    if(!evaluate(mid,em,e)) return false;
    return edge(a,mid,ea,em,depth+1,budget,e)&&edge(mid,b,em,eb,depth+1,budget,e);
  }
};
RigidGraspConstraint::RigidGraspConstraint(const pinocchio::Model& m,Q q,
  const Eigen::Isometry3d& l,const Eigen::Isometry3d& r,RigidGraspOptions o)
  :impl_(std::make_unique<Impl>(m,std::move(q),l,r,o)) {}
RigidGraspConstraint::~RigidGraspConstraint()=default;
bool RigidGraspConstraint::initialize(std::string& e) {
  auto& p=*impl_;p.initialized=false;
  if(!p.setup_error.empty()) {e=p.setup_error;return false;}
  if(!std::isfinite(p.options.position_tolerance_m)||p.options.position_tolerance_m<1e-5||p.options.position_tolerance_m>.01||
     !std::isfinite(p.options.orientation_tolerance_rad)||p.options.orientation_tolerance_rad<1e-4||p.options.orientation_tolerance_rad>.05) {
    e="invalid rigid-grasp position/orientation tolerances";return false;
  }
  if(!p.configuration(p.reference,e)) return false;
  const auto start=p.poses(p.reference);
  p.relative=start[0].inverse()*start[1];
  p.height_difference=start[0].translation().z()-start[1].translation().z();
  for(std::size_t i=0;i<start.size();++i)
    p.local_up[i]=start[i].rotation().transpose()*Eigen::Vector3d::UnitZ();
  p.initialized=true;
  if(!p.check(p.reference,e)) {p.initialized=false;e="rigid grasp start: "+e;return false;}
  return true;
}
bool RigidGraspConstraint::check(const Q& q,std::string& e) {return impl_->check(q,e);}
bool RigidGraspConstraint::checkTargets(const Eigen::Isometry3d& l,const Eigen::Isometry3d& r,std::string& e) const {
  if(!impl_->initialized || !Impl::isPose(l) || !Impl::isPose(r)) {
    e="rigid grasp requires a valid reference and calibrated TCP targets";return false;
  }
  const double violation=impl_->errorAt({l,r});
  if(!std::isfinite(violation) || violation>1.) {
    e="rigid grasp targets must preserve the initial relative pose, signed height difference and tilt";return false;
  }
  e.clear();return true;
}
bool RigidGraspConstraint::validatePath(const Path& path,std::string& e) {
  if(path.empty()) {e="empty rigid-grasp path";return false;}
  double previous=0;std::size_t budget=0;
  for(std::size_t i=0;i<path.size();++i) {
    double error;
    if(!impl_->evaluate(path[i],error,e)) {e+=" at sample "+std::to_string(i);return false;}
    if(i&&!impl_->edge(path[i-1],path[i],previous,error,0,budget,e)) return false;
    previous=error;
  }e.clear();return true;
}
bool RigidGraspConstraint::projectPath(Path& path,const Path& pinned,std::string& e) {
  if(path.empty()||!check(path.front(),e)||!check(path.back(),e)) {e="rigid grasp endpoints: "+e;return false;}
  for(const auto& q:pinned) if(!check(q,e)) return false;
  for(const auto& q:path) if(!impl_->configuration(q,e)) return false;
  if(validatePath(path,e)) {
    if(path.size()==2&&distance(path.front(),path.back())>1e-10) {
      Q mid=path.front();for(std::size_t j=0;j<mid.size();++j) mid[j]=.5*(mid[j]+path.back()[j]);
      path.insert(path.begin()+1,std::move(mid));
    }return true;
  }
  Path result{path.front()};
  for(std::size_t i=1;i<path.size();++i) {
    const auto count=std::max<std::size_t>(2,std::ceil(distance(path[i-1],path[i])/.025));
    if(result.size()+count>10000) {e="rigid grasp projection budget exceeded";return false;}
    for(std::size_t k=1;k<=count;++k) {
      Q q=path[i-1];const double alpha=double(k)/count;
      for(std::size_t j=0;j<q.size();++j) q[j]+=alpha*(path[i][j]-q[j]);
      const bool anchor=k==count&&(i+1==path.size()||std::any_of(pinned.begin(),pinned.end(),
        [&](const Q& p){return distance(p,path[i])<1e-10;}));
      if(anchor) q=path[i];else if(!impl_->project(q,e)) return false;
      if(distance(result.back(),q)>.2) {e="rigid grasp changed IK branch";return false;}
      result.push_back(std::move(q));
    }
  }
  if(!validatePath(result,e)) return false;
  path=std::move(result);return true;
}
bool RigidGraspConstraint::compensateLegPath(Path& path,std::string& e) {
  if(path.empty()||!check(path.front(),e)) {e="rigid LEG start: "+e;return false;}
  for(const auto& q:path) if(!impl_->configuration(q,e)) return false;
  Path result{path.front()};
  for(std::size_t i=1;i<path.size();++i) {
    const auto count=std::max<std::size_t>(1,std::ceil(distance(path[i-1],path[i])/.025));
    if(result.size()+count>10000) {e="rigid LEG compensation budget exceeded";return false;}
    for(std::size_t k=1;k<=count;++k) {
      Q q=path[i-1];const double alpha=double(k)/count;
      for(std::size_t j=0;j<q.size();++j) q[j]+=alpha*(path[i][j]-q[j]);
      if(k==count) q=path[i];
      for(int index:impl_->arms) q[index]=result.back()[index];
      if(!impl_->project(q,e)) return false;
      if(distance(result.back(),q)>.2) {e="rigid LEG compensation changed IK branch";return false;}
      result.push_back(std::move(q));
    }
  }
  if(result.size()==2) {
    // TOPPRA's clamped spline needs an interior point even for pure waist yaw.
    Q mid=result.front();for(std::size_t j=0;j<mid.size();++j) mid[j]=.5*(mid[j]+result.back()[j]);
    if(!impl_->project(mid,e)) return false;
    result.insert(result.begin()+1,std::move(mid));
  }
  if(!validatePath(result,e)) return false;
  path=std::move(result);e.clear();return true;
}
bool RigidGraspConstraint::checkMeasured(const std::vector<std::string>& names,const Q& values,std::string& e) {
  Q q;
  return impl_->measuredConfiguration(names, values, q, e) && check(q, e);
}
}
