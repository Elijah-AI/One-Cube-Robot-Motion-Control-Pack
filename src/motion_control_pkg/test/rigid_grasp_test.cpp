#include "motion_control_pkg/miracle_m_algo.hpp"
#include "motion_control_pkg/motion/tcp_level_plan.hpp"
#include "rigid_grasp_fixture.hpp"
#include "com_interfaces/action/move_pose.hpp"
#include "com_interfaces/rigid_grasp_goal.hpp"
#include <iostream>
#include <stdexcept>
using namespace motion_control_pkg;
using Q=std::vector<double>;
using Path=std::vector<Q>;
void require(bool ok,const std::string& e) {if(!ok) throw std::runtime_error(e);}
int main(int argc,char** argv) try {
  require(argc==2,"expected repository");std::string root=argv[1];
  MiracleMAlgo algo(root+"/src/onecube_robot_description/urdf/onecube_robot_description.urdf",root+"/src");
  const auto& m=algo.getModel();
  const RigidFixture fixture(algo);
  const auto& lt=fixture.left_tool;
  const auto& rt=fixture.right_tool;
  const Q& start=fixture.start;
  const auto idx=[&](const std::string& n){return m.joints[m.getJointId(n)].idx_q();};
  const motion::RigidGraspOptions options{true,.001,.005};std::string error;
  motion::RigidGraspConstraint grasp(m,start,lt,rt,options);
  require(grasp.initialize(error),error);
  Eigen::Isometry3d l,r;
  require(algo.getFramePoseAtConfiguration("base_link","gripper_base_l_link",start,l),"FK");
  require(algo.getFramePoseAtConfiguration("base_link","gripper_base_r_link",start,r),"FK");
  l=l*lt;r=r*rt;
  require(std::abs(l.translation().z()-r.translation().z())>.02,"expected unequal gripper heights");
  require(std::abs(l.rotation()(2,2))<.8 && std::abs(r.rotation()(2,2))<.8,"expected tilted grippers");
  require(grasp.checkTargets(l,r,error),error);
  auto shifted=r;shifted.translation().y()-=.01;
  require(!grasp.checkTargets(l,shifted,error),"stretch must reject");
  shifted=r;shifted.translation().z()+=.01;
  require(!grasp.checkTargets(l,shifted,error),"changing only the follower height must reject");
  shifted=r;shifted.translation()=l.translation()+Eigen::AngleAxisd(.04,Eigen::Vector3d::UnitZ())*
      (r.translation()-l.translation());
  require(!grasp.checkTargets(l,shifted,error),"keeping only the gripper separation distance is insufficient");
  shifted=r;shifted.linear()=Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitZ()).toRotationMatrix()*r.rotation();
  require(!grasp.checkTargets(l,shifted,error),"relative yaw change must reject");
  motion::TcpLevelConstraint level(m,start,true,true,lt,rt,.02);
  require(!level.initialize(error),"standalone TCP leveling must still reject this tilted start");
  Eigen::Isometry3d common=Eigen::Isometry3d::Identity();
  common.linear()=Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  common.translation()<<.12,-.08,.10;
  require(grasp.checkTargets(common*l,common*r,error),"world yaw and translation must preserve the initial tilt");
  for(const Eigen::Vector3d& axis:std::array<Eigen::Vector3d,2>{Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY()}) {
    common.linear()=Eigen::AngleAxisd(.12,axis).toRotationMatrix();
    const Eigen::Isometry3d left=common*l,right=common*r;
    require((left.inverse()*right).isApprox(l.inverse()*r,1e-12),"invalid common rotation fixture");
    require(!grasp.checkTargets(left,right,error),"common roll/pitch changed the measured box tilt");
  }
  // Rotate about the line of the contacts. Both heights and left_T_right
  // stay unchanged while the initial box tilt relative to gravity changes.
  const auto baseline=(r.translation()-l.translation()).normalized();
  common.linear()=Eigen::AngleAxisd(.10,baseline).toRotationMatrix();
  common.translation()=l.translation()-common.rotation()*l.translation();
  require((common*l).translation().isApprox(l.translation()) && (common*r).translation().isApprox(r.translation()),
          "invalid contact-axis rotation fixture");
  require(!grasp.checkTargets(common*l,common*r,error),"contact-axis roll escaped box tilt checking");
  // A small common roll falls within angular tolerance yet its lever arm
  // changes the signed left/right contact height difference by more than 1 mm.
  common.linear()=Eigen::AngleAxisd(.003,Eigen::Vector3d::UnitX()).toRotationMatrix();
  const double initial_dz=l.translation().z()-r.translation().z();
  const double final_dz=(common*l).translation().z()-(common*r).translation().z();
  require(std::abs(final_dz-initial_dz)>options.position_tolerance_m &&
          !grasp.checkTargets(common*l,common*r,error),"initial contact height difference escaped its tolerance");
  std::cout<<"PASS rigid geometry and rotated calibrated tools\n";

  Q bent=start;bent[idx("leg_joint1")]=.2;
  require(!grasp.validatePath({start,bent,start},error),"uncompensated leg pitch changed the box tilt");
  Q distorted=bent;distorted[idx("Joint4_R")]+=.06;
  require(!grasp.validatePath({start,distorted,start},error),"one-arm excursion must fail");
  Path path{start,bent,start};
  const bool projected=grasp.projectPath(path,{},error);require(projected,error);
  require(path.front()==start&&path.back()==start,"endpoints changed");
  require(grasp.validatePath(path,error),error);
  double peak=0;for(const auto& q:path) {
    peak=std::max(peak,q[idx("leg_joint1")]);
    for(const char* n:{"leg_joint2","leg_joint3","body_joint","head_pitch_joint","head_yaw_joint"})
      require(q[idx(n)]==start[idx(n)],"inactive joint changed");
  }
  require(std::abs(peak-.2)<1e-10,"leg waypoint lost");
  Path invalid{start,distorted};const auto before=invalid;
  require(!grasp.projectPath(invalid,{},error)&&invalid==before,"invalid endpoint must reject transactionally");
  auto invalid_tool=lt;invalid_tool.linear().col(0)*=2.;
  motion::RigidGraspConstraint wrong(m,start,invalid_tool,rt,options);
  require(!wrong.initialize(error),"a nonrigid tool transform must reject");
  std::cout<<"PASS coupled projection, interpolation, immutable legs and transactional errors\n";

  com_interfaces::action::MovePose::Goal goal;require(!goal.keep_grasp_rigid,"default off");
  goal.keep_grasp_rigid=true;goal.arm_id=7;require(com_interfaces::validateRigidGraspGoal(goal,error),error);
  for(unsigned id:{0,1,2,3,4,5,6}) {goal.arm_id=id;require(!com_interfaces::validateRigidGraspGoal(goal,error),"unsupported part");}
  goal.arm_id=7;goal.keep_tcp_level=true;require(!com_interfaces::validateRigidGraspGoal(goal,error),"conflicting flag");
  goal.keep_tcp_level=false;goal.control_mode=1;require(!com_interfaces::validateRigidGraspGoal(goal,error),"impedance");
  goal.control_mode=0;goal.synchronization_mode=1;require(!com_interfaces::validateRigidGraspGoal(goal,error),"unsynchronized");
  goal.synchronization_mode=0;goal.grasp_position_tolerance_m=0;require(!com_interfaces::validateRigidGraspGoal(goal,error),"zero tolerance");
  std::cout<<"PASS Action admission and default compatibility\n";

  Q measured=start;auto safety=std::make_shared<execution::MotionSafety>();
  std::uint64_t seq=0;bool stale=false;
  for(unsigned channel:{execution::kLeftSafety,execution::kRightSafety,execution::kLegSafety}) {
    std::vector<std::string> names;
    if(channel==execution::kLegSafety) names={"leg_joint1","leg_joint2","leg_joint3","body_joint"};
    else for(int j=1;j<=7;++j) names.push_back("Joint"+std::to_string(j)+(channel==execution::kLeftSafety?"_L":"_R"));
    std::vector<execution::SafetyJoint> specs;
    for(const auto& n:names) specs.push_back({n,m.lowerPositionLimit[idx(n)],m.upperPositionLimit[idx(n)],1.});
    safety->addChannel(channel,specs,[&,names](auto& sample,std::string&) {
      sample.position.clear();for(const auto& n:names) sample.position.push_back(measured[idx(n)]);
      sample.velocity.assign(names.size(),0.);sample.sequence=++seq;
      sample.acquired=execution::SafetyClock::now()-std::chrono::milliseconds(stale?1000:1);return true;
    });
  }
  safety->poll();execution::installMotionSafety(safety);
  {
    motion::TcpLevelPlan plan(false,m,start,true,true,true,lt,rt,.02,options);
    require(plan.initialize(error)&&plan.startMonitoring(error),error);
    measured[idx("Joint2_R")]+=.03;safety->poll();
    require(safety->latched(),"measured grasp violation must latch command fence");
    require(!safety->command(execution::kArmSafety,error),"fault must block commands");
  }
  execution::installMotionSafety(nullptr);
  std::vector<std::string> missing{"Joint1_L"};
  require(!grasp.checkMeasured(missing,{start[idx("Joint1_L")]},error),"incomplete feedback accepted");
  std::cout<<"PASS independent measured grasp monitor, missing feedback and command fence\n";
  return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
