#include "motion_control_pkg/miracle_m_algo.hpp"
#include "motion_control_pkg/motion/tcp_level_plan.hpp"
#include "com_interfaces/action/move_pose.hpp"
#include "com_interfaces/rigid_grasp_goal.hpp"
#include "rigid_grasp_fixture.hpp"
#include <iostream>
#include <stdexcept>
using namespace motion_control_pkg;
using Q=std::vector<double>;
using Path=std::vector<Q>;
void require(bool ok,const std::string& e) {if(!ok) throw std::runtime_error(e);}
int main(int argc,char** argv) try {
  require(argc==2,"expected repository");std::string root=argv[1];
  MiracleMAlgo algo(root+"/src/onecube_robot_description/urdf/onecube_robot_description.urdf",root+"/src");
  RigidFixture fixture(algo,root);
  const auto& m=algo.getModel();
  const auto& start=fixture.start;
  const auto& lt=fixture.left_tool;
  const auto& rt=fixture.right_tool;
  const auto idx=[&](const std::string& n){return m.joints[m.getJointId(n)].idx_q();};
  const motion::RigidGraspOptions options{true,.001,.005};std::string error;
  motion::RigidGraspConstraint grasp(m,start,lt,rt,options);
  require(grasp.initialize(error),error);
  Eigen::Isometry3d l,r;
  require(algo.getFramePoseAtConfiguration("base_link","gripper_base_l_link",start,l),"FK");
  require(algo.getFramePoseAtConfiguration("base_link","gripper_base_r_link",start,r),"FK");
  l=l*lt;r=r*rt;
  require(grasp.checkTargets(l,r,error),error);
  auto shifted=r;shifted.translation().y()-=.01;
  require(!grasp.checkTargets(l,shifted,error),"stretch must reject");
  shifted=r;shifted.translation().z()+=.01;
  require(!grasp.checkTargets(l,shifted,error),"different contact heights must reject");
  shifted=r;shifted.linear()=Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitZ()).toRotationMatrix()*r.rotation();
  require(!grasp.checkTargets(l,shifted,error),"relative yaw change must reject");
  motion::TcpLevelConstraint legacy(m,start,true,true,lt,rt,.02);
  require(legacy.initialize(error)&&legacy.checkTarget(false,shifted,error),"legacy yaw is unconstrained control");
  Eigen::Isometry3d common=Eigen::Isometry3d::Identity();
  common.linear()=Eigen::AngleAxisd(3.,Eigen::Vector3d::UnitZ()).toRotationMatrix();common.translation().z()=.1;
  require(grasp.checkTargets(common*l,common*r,error),"common yaw/translation must stay free");
  std::cout<<"PASS rigid geometry and rotated calibrated tools\n";

  // Start with one tool facing up and the other oblique, 14 mm lower.
  Eigen::Isometry3d left=l,right=r;
  left.linear().setIdentity();
  right.linear()=Eigen::AngleAxisd(.6,Eigen::Vector3d::UnitX()).toRotationMatrix();
  right.translation().z()=left.translation().z()-.014;
  const Eigen::Isometry3d left_tool=lt*l.inverse()*left,right_tool=rt*r.inverse()*right;
  const motion::RigidGraspOptions captured{true,.002,.005,motion::GraspReference::MeasuredStart};
  motion::RigidGraspConstraint carried(m,start,left_tool,right_tool,captured);
  require(carried.initialize(error),error);
  require(carried.checkTargets(common*left,common*right,error),"initial grasp must allow common yaw and translation");
  auto altered=right;
  altered.translation().y()+=.00199;
  require(carried.checkTargets(left,altered,error),"relative drift within 2 mm rejected");
  altered.translation().y()+=.00002;
  require(!carried.checkTargets(left,altered,error),"relative drift above 2 mm accepted");
  altered=right;altered.linear()=right.rotation()*Eigen::AngleAxisd(.006,Eigen::Vector3d::UnitZ());
  require(!carried.checkTargets(left,altered,error),"relative rotation outside tolerance accepted");
  auto tipped=Eigen::Isometry3d::Identity();
  tipped.linear()=Eigen::AngleAxisd(.02,Eigen::Vector3d::UnitY()).toRotationMatrix();
  require(!carried.checkTargets(tipped*left,tipped*right,error),"common pitch changed while preserving relative geometry");
  tipped.linear()=Eigen::AngleAxisd(.0048,Eigen::Vector3d::UnitX()).toRotationMatrix();
  const auto tipped_left=tipped*left,tipped_right=tipped*right;
  const double dz=tipped_left.translation().z()-tipped_right.translation().z();
  require(std::abs(dz-.014)>.002,"test requires more than 2 mm of signed height drift");
  require(!carried.checkTargets(tipped_left,tipped_right,error),"height difference drift accepted within tilt tolerance");
  motion::RigidGraspConstraint top_only(m,start,left_tool,right_tool,options);
  require(!top_only.initialize(error),"top suction must still reject this start");
  std::cout<<"PASS measured-start grasp and 2 mm relative position boundary\n";

  Q bent=start;bent[idx("leg_joint1")]=.2;
  Path path{start,bent,start};const auto raw=path;
  require(!grasp.validatePath(path,error),"uncompensated leg path must fail");
  const bool projected=grasp.projectPath(path,{},error);require(projected,error);
  require(path.front()==start&&path.back()==start,"endpoints changed");
  require(grasp.validatePath(path,error),error);
  double peak=0;for(const auto& q:path) {
    peak=std::max(peak,q[idx("leg_joint1")]);
    for(const char* n:{"leg_joint2","leg_joint3","body_joint","head_pitch_joint","head_yaw_joint"})
      require(q[idx(n)]==start[idx(n)],"inactive joint changed");
  }
  require(std::abs(peak-.2)<1e-10,"leg waypoint lost");
  Path invalid{start,bent};const auto before=invalid;
  require(!grasp.projectPath(invalid,{},error)&&invalid==before,"invalid endpoint must reject transactionally");
  motion::RigidGraspConstraint wrong(m,start,Eigen::Isometry3d::Identity(),Eigen::Isometry3d::Identity(),options);
  require(!wrong.initialize(error),"wrong tool calibration must reject");
  std::cout<<"PASS coupled projection, interpolation, immutable legs and transactional errors\n";

  com_interfaces::action::MovePose::Goal goal;require(!goal.keep_grasp_rigid,"default off");
  require(!goal.constrain_final_body_tilt && goal.final_body_tilt_deg == 0, "body tilt must default off");
  goal.constrain_final_body_tilt = true;
  goal.arm_id = 5;
  require(!com_interfaces::validateRigidGraspGoal(goal, error), "body tilt needs a rigid grasp");
  goal.keep_grasp_rigid = true;
  for (const unsigned id : {0, 1, 2, 3, 4, 7}) {
    goal.arm_id = id;
    require(!com_interfaces::validateRigidGraspGoal(goal, error), "body tilt needs a WBC leader");
  }
  goal.arm_id = 6;
  for (const double invalid : {181.0, -181.0, std::numeric_limits<double>::quiet_NaN()}) {
    goal.final_body_tilt_deg = invalid;
    require(!com_interfaces::validateRigidGraspGoal(goal, error), "invalid body tilt accepted");
  }
  goal.final_body_tilt_deg = 0;
  goal.constrain_final_body_tilt = false;
  goal.keep_grasp_rigid=true;goal.arm_id=7;require(com_interfaces::validateRigidGraspGoal(goal,error),error);
  for(unsigned id:{0,1,5,6}) {
    goal.arm_id=id;require(com_interfaces::validateRigidGraspGoal(goal,error),"MoveP leader");
    goal.enable_move_line=true;require(!com_interfaces::validateRigidGraspGoal(goal,error),"leader MoveL");
    goal.enable_move_line=false;
  }
  for(unsigned id:{2,3,4,8}) {goal.arm_id=id;require(!com_interfaces::validateRigidGraspGoal(goal,error),"unsupported part");}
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
