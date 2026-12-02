#include "whole_body_hardware_traps.hpp"
#include "rigid_grasp_fixture.hpp"
#include "motion_control_pkg/execution/control_period.hpp"
#include "motion_control_pkg/execution/motion_safety.hpp"
#include "motion_control_pkg/kinematics/transform_utils.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <iostream>

using namespace motion_control_pkg::execution;
static void require(bool ok,const std::string& e) {if(!ok) throw std::runtime_error(e);}

class FakeWholeBodyBackend final : public WholeBodyExecutionBackend {
public:
  std::shared_ptr<MiracleMAlgo> model;
  rclcpp::Node::SharedPtr node;
  std::vector<double> q;
  std::mutex mutex;
  std::string scenario;
  std::array<std::vector<std::string>,4> names;
  std::array<std::uint64_t,4> seq{};
  std::atomic<int> reservations{0},dispatches{0},canceled_children{0};
  std::atomic<bool> injected{false};
  std::atomic<std::size_t> prepared_samples{0};
  std::array<std::atomic<std::size_t>,3> sent{{0,0,0}};
  std::array<Path,3> rigid_commands;
  std::atomic<unsigned> completion_frames{0};
  Time arm_start{},leg_start{};
  FakeWholeBodyBackend(std::shared_ptr<MiracleMAlgo> m,rclcpp::Node::SharedPtr n,std::vector<double> start,std::string mode)
    :model(std::move(m)),node(std::move(n)),q(std::move(start)),scenario(std::move(mode)) {
    for(unsigned a=0;a<2;++a) for(int j=1;j<=7;++j) names[a].push_back("Joint"+std::to_string(j)+(a?"_R":"_L"));
    names[2]={"leg_joint1","leg_joint2","leg_joint3","body_joint"};
    names[3]={"head_yaw_joint","head_pitch_joint"};
    if (poseAction()) {
      // The actual asymmetric MoveP start differs from the planning model cache.
      q[index("Joint4_R")] += .12;
      q[index("body_joint")] += .08;
    }
  }
  bool rigidPose() const {return scenario=="rigid_move_pose";}
  bool poseAction() const {return rigidPose() || scenario=="coordinated_success" || scenario=="coordinated_follower_fault";}
  int index(const std::string& name) const {const auto& m=model->getModel();return m.joints[m.getJointId(name)].idx_q();}
  bool reserve_arms(bool l,bool r,std::string&) override {require(l&&r,"must reserve both arms");reservations+=2;return true;}
  bool reserve_legs(std::string&) override {++reservations;return true;}
  bool reserve_head(std::string& e) override {
    if(scenario=="head_busy") {e="injected head busy";return false;}
    ++reservations;return true;
  }
  void release_arms(bool,bool) noexcept override {reservations-=2;}
  void release_legs() noexcept override {--reservations;}
  void release_head() noexcept override {--reservations;}
  bool arm_limits(bool,std::vector<double>& v,std::vector<double>& a,std::vector<double>& j) const override {
    v.assign(7,.6);a.assign(7,1.2);j.assign(7,6);return true;
  }
  bool read_body_state(sensor_msgs::msg::JointState& out,std::string&) override {
    std::lock_guard<std::mutex> lock(mutex);
    out.header.stamp=node->now()-rclcpp::Duration::from_seconds(scenario=="stale_start"?1.:0.);
    for(const auto& channel:names) for(const auto& name:channel) {
      if(scenario=="missing_start" && name=="Joint7_R") continue;
      out.name.push_back(name);out.position.push_back(q[index(name)]);
      out.velocity.push_back(scenario=="moving_start"?.1:0);
    }
    return true;
  }
  bool prepare_dispatch(const Path& l,const Path& r,const Path& p,std::uint8_t mode,std::string& e) override {
    require(reservations==(poseAction()?3:4) && mode==0,"dispatch without all resource reservations");
    require(l.size()==r.size() && l.size()==p.size(),"unsynchronized path lengths");
    prepared_samples=p.size();
    if(scenario=="prepare_failure") {e="injected preparation failure";return false;}
    if(scenario=="start_changed") {std::lock_guard<std::mutex> lock(mutex);q[index("body_joint")]+=.03;}
    return true;
  }
  bool send(unsigned channel,const std::vector<double>& target,std::string& error) {
    auto permit=motionSafety()->command(1U<<channel,error);
    if(!permit || !permit.validate(1U<<channel,target)) return false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if(scenario!="not_at_target") for(std::size_t j=0;j<target.size();++j) q[index(names[channel][j])]=target[j];
    }
    if (!permit.committed(1U<<channel,target)) return false;
    if(rigidPose()) rigid_commands[channel].push_back(target);
    ++sent[channel];
    return true;
  }
  template<class Send>
  bool stream(std::size_t count, Time start, const Cancel& cancel, Send send_sample) {
    for (std::size_t i=0; i<count; ++i) {
      std::this_thread::sleep_until(start+kDualArmControlPeriod*i);
      if (cancel->requested()) {++canceled_children;return false;}
      if (!send_sample(i)) return false;
    }
    return true;
  }
  bool delay(const Cancel& cancel,std::string& error) {
    for(int i=0;i<40;++i) {
      if(i==5 && (scenario=="grasp_violation" || scenario=="box_tilt_drift" || scenario=="head_moved") &&
         !injected.exchange(true)) {
        std::lock_guard<std::mutex> lock(mutex);
        // A common leg pitch moves both tools together. Their relative SE(3)
        // is intact while the measured box tilt leaves the captured reference.
        const char* name="Joint2_R";
        if(scenario=="head_moved") name="head_pitch_joint";
        if(scenario=="box_tilt_drift") name="leg_joint1";
        q[index(name)]+=.03;
      }
      if(cancel->requested()) {++canceled_children;error="injected child observed cancel";return false;}
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  }
  bool execute_arms(const Path& l,const Path& r,std::uint8_t,Time start,const Cancel& cancel,std::string& error) override {
    arm_start=start;++dispatches;std::this_thread::sleep_until(start);
    if (poseAction()) return stream(l.size(),start,cancel,[&](std::size_t i){
      return send(0,l[i],error) && send(1,r[i],error);
    });
    if(scenario=="arm_failure") {error="injected arm transport failure";return false;}
    return delay(cancel,error) && send(0,l.back(),error) && send(1,r.back(),error);
  }
  bool execute_legs(const Path& p,Time start,const Cancel& cancel,std::string& error) override {
    leg_start=start;++dispatches;std::this_thread::sleep_until(start);
    if (poseAction()) return stream(p.size(),start,cancel,[&](std::size_t i){return send(2,p[i],error);});
    if(scenario=="child_failure") {error="injected leg transport failure";return false;}
    return delay(cancel,error) && send(2,p.back(),error);
  }
  bool safety_sample(unsigned channel,SafetySample& s,std::string&) {
    std::lock_guard<std::mutex> lock(mutex);
    s.acquired=SafetyClock::now()-std::chrono::milliseconds(scenario=="stale_runtime" && dispatches>0?1000:0);
    s.sequence=++seq[channel];
    for(const auto& name:names[channel]) {s.position.push_back(q[index(name)]);s.velocity.push_back(0);}
    if (scenario=="coordinated_follower_fault" && channel==1 && sent[1]>prepared_samples/3) {
      s.position[3]+=.12;
      injected=true;
    }
    return true;
  }
  bool read_completion_feedback(WholeBodyCompletionFeedback& out,std::string&) override {
    std::lock_guard<std::mutex> lock(mutex);
    ++completion_frames;
    for(unsigned arm=0;arm<2;++arm) {
      auto& f=out.arms.arms[arm];f.current_state=1;f.low_speed=scenario!="not_stopped";
      f.feedback_sequence=++seq[arm];f.acquired=SafetyClock::now();
      for(unsigned j=0;j<7;++j) f.joint_position[j]=q[index(names[arm][j])]*180/3.141592653589793;
    }
    out.leg_sequence=++seq[2];
    for(unsigned j=0;j<4;++j) out.leg_positions[j]=q[index(names[2][j])];
    return true;
  }
};

template<class Action>
auto runAction(WholeBodyModule& whole, FakeWholeBodyBackend& backend, const typename Action::Goal& goal,
               const char* name, void (WholeBodyModule::*start)(std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>>)) {
  auto server=rclcpp_action::create_server<Action>(backend.node,name,
      [](const auto&,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::ACCEPT;},
      [&](auto handle){(whole.*start)(handle);});
  auto client=rclcpp_action::create_client<Action>(backend.node,name);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(backend.node);
  const auto await=[&](const auto& future, std::chrono::seconds timeout, const char* message){
    require(executor.spin_until_future_complete(future,timeout)==rclcpp::FutureReturnCode::SUCCESS,message);
    return future.get();
  };
  require(client->wait_for_action_server(std::chrono::seconds(3)),"no local test action server");
  auto handle=await(client->async_send_goal(goal),std::chrono::seconds(3),"goal acceptance timeout");
  require(bool(handle),"test goal rejected");
  auto result=client->async_get_result(handle);
  if(backend.scenario=="cancel") {
    const auto until=Time::clock::now()+std::chrono::seconds(3);
    while(backend.dispatches<2 && Time::clock::now()<until) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    await(client->async_cancel_goal(handle),std::chrono::seconds(2),"cancel response timeout");
  }
  const auto outcome=await(result,std::chrono::seconds(15),"Action terminal timeout");
  const auto until=Time::clock::now()+std::chrono::seconds(1);
  while(!whole.is_idle() && Time::clock::now()<until) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  require(whole.is_idle() && backend.reservations==0,"leaked action resources");
  return outcome;
}

static void runMovePose(WholeBodyModule& whole, FakeWholeBodyBackend& backend, const RigidFixture& fixture) {
  using namespace motion_control_pkg::kinematics;
  const auto tcp=[&](const std::vector<double>& q, bool left){
    Eigen::Isometry3d flange;
    require(backend.model->getFramePoseAtConfiguration("base_link",
        left?"gripper_base_l_link":"gripper_base_r_link",q,flange),"missing measured flange FK");
    return flange*(left?fixture.left_tool:fixture.right_tool);
  };
  const auto start=backend.q;
  auto target=start;
  if(backend.rigidPose()) target[backend.index("body_joint")]+=.12;
  else {
    target[backend.index("Joint4_L")]+=.10;
    target[backend.index("Joint2_R")]+=.08;
  }
  const auto left=tcp(target,true),right=tcp(target,false);
  const auto initial_left=tcp(start,true),initial_right=tcp(start,false);
  const auto initial_relative=initial_left.inverse()*initial_right;
  const auto final_relative=left.inverse()*right;
  const double relative_turn=Eigen::Quaterniond(initial_relative.linear()).angularDistance(Eigen::Quaterniond(final_relative.linear()));
  MovePose::Goal goal;
  goal.arm_id=MovePose::Goal::WHOLE_BODY_BOTH;
  goal.left_target_pose.header.frame_id=goal.right_target_pose.header.frame_id="base_link";
  goal.left_target_pose.pose=isometryToPose(left);
  goal.right_target_pose.pose=isometryToPose(right);
  Eigen::Isometry3d initial_body;
  if(backend.rigidPose()) {
    goal.keep_grasp_rigid=true;
    goal.whole_body_waist_only=true;
    require(initial_relative.isApprox(final_relative,1e-10),"rigid goal changes the measured grasp");
    const auto cached_relative=tcp(fixture.start,true).inverse()*tcp(fixture.start,false);
    require(Eigen::Quaterniond(cached_relative.linear()).angularDistance(Eigen::Quaterniond(initial_relative.linear()))>.05,
            "rigid fixture must distinguish the measured grasp from the planning cache");
    require(backend.model->getFramePoseAtConfiguration("base_link","body_link",start,initial_body),"initial body FK");
    goal.left_target_pose.header.frame_id="body_link";
    goal.left_target_pose.pose=isometryToPose(initial_body.inverse()*left);
  } else {
    goal.coordination_mode=MovePose::Goal::COORDINATION_LEFT_LEADER;
    require(relative_turn>.04,"leader/follower fixture must change the relative orientation");
  }
  goal.enable_collision_check=MovePose::Goal::COLLISION_SELF;
  goal.speed=.35;
  goal.timeout_ms=12000;
  const auto outcome=runAction<MovePose>(whole,backend,goal,"/offline_coordinated_move_pose",
                                        &WholeBodyModule::start_execution_move_pose);
  require(backend.dispatches==2 && backend.arm_start==backend.leg_start,
          "coordinated children did not dispatch from a common start: "+outcome.result->error_message);
  if (backend.scenario=="coordinated_follower_fault") {
    require(backend.injected && motionSafety()->latched() &&
            motionSafety()->status().find("measured path constraint: leader/follower")!=std::string::npos,
            "follower drift did not latch the registered measured path constraint: "+motionSafety()->status());
    require(outcome.result->error_message.find("measured path constraint: leader/follower")!=std::string::npos,
            "Action result lost the measured follower fault: "+outcome.result->error_message);
    require(outcome.code==rclcpp_action::ResultCode::ABORTED && !outcome.result->success &&
            backend.sent[0]<backend.prepared_samples && backend.sent[1]<backend.prepared_samples &&
            backend.sent[2]<backend.prepared_samples && backend.completion_frames==0,
            "continued streaming after the injected measured follower drift");
  } else {
    require(outcome.code==rclcpp_action::ResultCode::SUCCEEDED && outcome.result->success,
            "coordinated MoveP did not settle: "+outcome.result->error_message);
    require(backend.prepared_samples>2 && backend.sent[0]==backend.prepared_samples &&
            backend.sent[1]==backend.prepared_samples && backend.sent[2]==backend.prepared_samples &&
            backend.completion_frames>1,"missing full trajectory or measured settlement samples");
    const auto verify=[&](bool is_left,const Eigen::Isometry3d& expected,double reported){
      const auto actual=tcp(backend.q,is_left);
      const auto distance=(actual.translation()-expected.translation()).norm();
      const auto angle=Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(expected.linear()));
      require(distance<=kGoalTranslationToleranceM && angle<=kGoalRotationToleranceRad &&
              std::abs(distance-reported)<1e-9,"Action result does not match measured TCP FK");
    };
    verify(true,left,outcome.result->left_final_distance_error_m);
    verify(false,right,outcome.result->right_final_distance_error_m);
    if(backend.rigidPose()) {
      const auto waist=backend.index("body_joint");
      require(std::abs(backend.q[waist]-start[waist])>.02,"body_link must move during this regression");
      Eigen::Isometry3d final_body;
      require(backend.model->getFramePoseAtConfiguration("base_link","body_link",backend.q,final_body),"terminal body FK");
      const auto old_reference=initial_body.inverse()*left;
      const auto moving_reference=final_body.inverse()*tcp(backend.q,true);
      require((old_reference.translation()-moving_reference.translation()).norm()>2*kGoalTranslationToleranceM,
              "fixture does not distinguish frozen and moving planning frames");
      double max_translation=0.,max_rotation=0.,max_height=0.,max_tilt=0.;
      const auto tilt=[](const Eigen::Isometry3d& a,const Eigen::Isometry3d& b){
        return std::acos(std::clamp(a.rotation().row(2).dot(b.rotation().row(2)),-1.,1.));
      };
      for(std::size_t i=0;i<backend.prepared_samples;++i) {
        auto active=backend.rigid_commands[0].at(i);
        for(unsigned channel:{1U,2U}) {
          const auto& group=backend.rigid_commands[channel].at(i);
          active.insert(active.end(),group.begin(),group.end());
        }
        std::vector<double> full;
        require(backend.model->mergeWholeBodyJoints(start,true,true,active,full),"bad dispatched rigid command");
        const auto a=tcp(full,true),b=tcp(full,false);
        const auto relative=a.inverse()*b;
        max_translation=std::max(max_translation,(relative.translation()-initial_relative.translation()).norm());
        max_rotation=std::max(max_rotation,Eigen::Quaterniond(relative.linear()).angularDistance(Eigen::Quaterniond(initial_relative.linear())));
        max_height=std::max(max_height,std::abs((a.translation().z()-b.translation().z())-
            (initial_left.translation().z()-initial_right.translation().z())));
        max_tilt=std::max({max_tilt,tilt(initial_left,a),tilt(initial_right,b)});
      }
      require(std::max(max_translation,max_height)<=goal.grasp_position_tolerance_m &&
              std::max(max_rotation,max_tilt)<=goal.grasp_orientation_tolerance_rad,
              "dispatched commands changed the measured gripper reference");
      std::cout<<"rigid body_link MoveP waist_turn_rad="<<backend.q[waist]-start[waist]
               <<" relative_mm="<<max_translation*1000<<" relative_rad="<<max_rotation
               <<" height_error_mm="<<max_height*1000<<" tilt_error_rad="<<max_tilt<<'\n';
    }
    std::cout<<"WBC relative orientation change="<<relative_turn<<" rad; measured TCP error left="
             <<outcome.result->left_final_distance_error_m<<" m, right="<<outcome.result->right_final_distance_error_m<<" m\n";
  }
  std::cout<<"PASS WBC MoveP Action "<<backend.scenario<<" samples="<<backend.sent[1]<<"/"<<backend.prepared_samples
           <<" completion_frames="<<backend.completion_frames<<" result="<<outcome.result->error_message<<std::endl;
}

int main(int argc,char** argv) try {
  require(argc==2,"expected repository path");
  const std::string repo=argv[1];
  auto model=std::make_shared<MiracleMAlgo>(repo+"/src/onecube_robot_description/urdf/onecube_robot_description.urdf",repo+"/src");
  model->setCollisionCheckMode(0);
  RigidFixture fixture(*model);
  const auto initial=fixture.start;
  rclcpp::init(0,nullptr);
  unsigned cases=0;
  for(const std::string scenario:{"success","head_busy","stale_start","missing_start","moving_start","prepare_failure","start_changed","child_failure","arm_failure","grasp_violation","box_tilt_drift","head_moved","stale_runtime","cancel","not_at_target","not_stopped","coordinated_success","coordinated_follower_fault","rigid_move_pose"}) {
    auto node=std::make_shared<rclcpp::Node>("whole_body_offline_"+scenario);
    auto backend=std::make_shared<FakeWholeBodyBackend>(model,node,initial,scenario);
    auto safety=std::make_shared<MotionSafety>();
    const auto& pm=model->getModel();
    for(unsigned channel=0;channel<4;++channel) {
      std::vector<SafetyJoint> joints;
      for(const auto& n:backend->names[channel]) {
        const auto& j=pm.joints[pm.getJointId(n)];
        joints.push_back({n,pm.lowerPositionLimit[j.idx_q()],pm.upperPositionLimit[j.idx_q()],pm.velocityLimit[j.idx_v()]});
      }
      safety->addChannel(1U<<channel,joints,[backend,channel](auto& s,auto& e){return backend->safety_sample(channel,s,e);});
    }
    installMotionSafety(safety);safety->start();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const std::string frame=backend->rigidPose()?"body_link":"base_link";
    WholeBodyModule whole(node,model,nullptr,nullptr,frame,fixture.left_tool,fixture.right_tool,backend);
    const auto clean=[&] {safety->stop();installMotionSafety(nullptr);};
    try {
      if (backend->poseAction()) {
        runMovePose(whole,*backend,fixture);
        clean();++cases;continue;
      }
      MoveJoints::Goal goal;goal.arm_id=4;goal.keep_grasp_rigid=true;
      goal.joint_name={"body_joint"};goal.position={scenario=="not_at_target"?.05:.01};
      if(scenario=="box_tilt_drift") {
        goal.joint_name={"leg_joint1","leg_joint2","leg_joint3","body_joint"};
        goal.position={.01,0.,0.,0.};
      }
      goal.speed=.5;goal.timeout_ms=8000;
      const auto outcome=runAction<MoveJoints>(whole,*backend,goal,"/offline_leg_rigid",
                                               &WholeBodyModule::start_execution_move_joints);
      require(outcome.result->success==(scenario=="success"),"unexpected result: "+scenario+": "+outcome.result->error_message);
      if(scenario=="success") require(outcome.code==rclcpp_action::ResultCode::SUCCEEDED && backend->arm_start==backend->leg_start,"common start or success result missing");
      if(scenario=="cancel") require(outcome.code==rclcpp_action::ResultCode::CANCELED && backend->canceled_children==2,"children did not both cancel");
      if(scenario=="child_failure") require(backend->canceled_children>=1,"arm worker continued after leg failure");
      if(scenario=="arm_failure") require(backend->canceled_children>=1,"leg worker continued after arm failure");
      if(scenario=="box_tilt_drift")
        require(backend->injected && safety->latched() && safety->status().find("measured path constraint: rigid grasp")!=std::string::npos,
                "common box tilt drift escaped the measured rigid-grasp constraint: "+
                outcome.result->error_message+"; "+safety->status());
      if(scenario=="grasp_violation" || scenario=="box_tilt_drift" || scenario=="head_moved" || scenario=="stale_runtime")
        require(backend->canceled_children==2,"both workers must cancel on measured state fault");
      if(scenario=="head_busy" || scenario=="stale_start" || scenario=="missing_start" || scenario=="moving_start" || scenario=="prepare_failure" || scenario=="start_changed")
        require(backend->dispatches==0,"sent samples after pre-dispatch rejection");
      std::cout<<"PASS LEG Action "<<scenario<<" dispatches="<<backend->dispatches<<" result="<<outcome.result->error_message<<std::endl;
      clean();++cases;
    } catch(...) {clean();throw;}
  }
  rclcpp::shutdown();std::cout<<"TOTAL "<<cases<<" whole-body Action cases PASS; simulated feedback only\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';if(rclcpp::ok()) rclcpp::shutdown();return 1;}
