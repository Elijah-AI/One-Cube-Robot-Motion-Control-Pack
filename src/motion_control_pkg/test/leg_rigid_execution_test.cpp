#include "whole_body_hardware_traps.hpp"
#include "rigid_grasp_fixture.hpp"
#include "motion_control_pkg/execution/motion_safety.hpp"
#include "motion_control_pkg/kinematics/transform_utils.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <limits>
#include <mutex>
#include <iostream>

using namespace motion_control_pkg::execution;
static void require(bool ok,const std::string& e) {if(!ok) throw std::runtime_error(e);}

class FakeLegBackend final : public WholeBodyExecutionBackend {
public:
  std::shared_ptr<MiracleMAlgo> model;
  rclcpp::Node::SharedPtr node;
  std::vector<double> q;
  std::mutex mutex;
  std::string scenario;
  int leader_id{-1};
  std::array<std::vector<std::string>,4> names;
  std::array<std::uint64_t,4> seq{};
  std::atomic<int> reservations{0},dispatches{0},canceled_children{0};
  std::atomic<bool> injected{false};
  Time arm_start{},leg_start{};
  FakeLegBackend(std::shared_ptr<MiracleMAlgo> m,rclcpp::Node::SharedPtr n,std::vector<double> start,std::string mode)
    :model(std::move(m)),node(std::move(n)),q(std::move(start)),scenario(std::move(mode)) {
    for(unsigned a=0;a<2;++a) for(int j=1;j<=7;++j) names[a].push_back("Joint"+std::to_string(j)+(a?"_R":"_L"));
    names[2]={"leg_joint1","leg_joint2","leg_joint3","body_joint"};
    names[3]={"head_yaw_joint","head_pitch_joint"};
  }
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
    require(reservations==(leader_id<0 ? 4 : 3) && mode==0,"dispatch without all resource reservations");
    require(!l.empty() && l.size()==r.size(),"unsynchronized arm path lengths");
    if (leader_id==0 || leader_id==1) require(p.empty(),"arm-only MoveP prepared leg commands");
    else require(p.size()==l.size(),"unsynchronized leg path length");
    if(scenario=="prepare_failure") {e="injected preparation failure";return false;}
    if(scenario=="start_changed") {std::lock_guard<std::mutex> lock(mutex);q[index("body_joint")]+=.03;}
    return true;
  }
  bool send(unsigned channel,const std::vector<double>& target,std::string& error) {
    auto permit=motionSafety()->command(1U<<channel,error);
    if(!permit || !permit.validate(1U<<channel,target)) return false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if(scenario!="not_at_target" && scenario!="leader_6_measured_tilt") for(std::size_t j=0;j<target.size();++j) q[index(names[channel][j])]=target[j];
    }
    return permit.committed(1U<<channel,target);
  }
  bool delay(const Cancel& cancel,std::string& error) {
    for(int i=0;i<40;++i) {
      if(i==5 && (scenario=="grasp_violation" || scenario=="leader_slip" || scenario=="head_moved") && !injected.exchange(true)) {
        std::lock_guard<std::mutex> lock(mutex);
        q[index(scenario=="head_moved"?"head_pitch_joint":"Joint2_R")]+=.03;
      }
      if(cancel->requested()) {++canceled_children;error="injected child observed cancel";return false;}
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  }
  bool execute_arms(const Path& l,const Path& r,std::uint8_t,Time start,const Cancel& cancel,std::string& error) override {
    arm_start=start;++dispatches;std::this_thread::sleep_until(start);
    if(scenario=="arm_failure") {error="injected arm transport failure";return false;}
    return delay(cancel,error) && send(0,l.back(),error) && send(1,r.back(),error);
  }
  bool execute_legs(const Path& p,Time start,const Cancel& cancel,std::string& error) override {
    leg_start=start;++dispatches;std::this_thread::sleep_until(start);
    if(scenario=="child_failure") {error="injected leg transport failure";return false;}
    return delay(cancel,error) && send(2,p.back(),error);
  }
  bool safety_sample(unsigned channel,SafetySample& s,std::string&) {
    std::lock_guard<std::mutex> lock(mutex);
    s.acquired=SafetyClock::now()-std::chrono::milliseconds(scenario=="stale_runtime" && dispatches>0?1000:0);
    s.sequence=++seq[channel];
    for(const auto& name:names[channel]) {s.position.push_back(q[index(name)]);s.velocity.push_back(0);}
    return true;
  }
  bool read_completion_feedback(WholeBodyCompletionFeedback& out,std::string&) override {
    std::lock_guard<std::mutex> lock(mutex);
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

static void exerciseLeaderAction(WholeBodyModule& whole, FakeLegBackend& backend, const RigidFixture& fixture) {
  using namespace std::chrono_literals;
  auto node=backend.node;
  auto server=rclcpp_action::create_server<MovePose>(node,"/offline_rigid_leader",
    [](const auto&,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
    [](auto){return rclcpp_action::CancelResponse::ACCEPT;},
    [&](auto handle){whole.start_execution_move_pose(handle);});
  auto client=rclcpp_action::create_client<MovePose>(node,"/offline_rigid_leader");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  require(client->wait_for_action_server(3s),"leader Action unavailable");
  MovePose::Goal goal;
  goal.arm_id=backend.leader_id; goal.keep_grasp_rigid=true; goal.grasp_position_tolerance_m=.002;
  goal.speed=.3; goal.timeout_ms=10000; goal.target_pose.header.frame_id="base_link";
  const bool left=goal.arm_id==0 || goal.arm_id==5;
  Eigen::Isometry3d master;
  require(backend.model->getFramePoseAtConfiguration("base_link",left?"gripper_base_l_link":"gripper_base_r_link",
        backend.q,master),"leader FK");
  master=master*(left ? fixture.left_tool : fixture.right_tool);
  if (backend.scenario == "leader_5_upright" || backend.scenario == "leader_6_measured_tilt") {
    // Same TCP target, new body direction. The terminal IK must still run.
    goal.constrain_final_body_tilt = true;
    goal.final_body_tilt_deg = backend.scenario == "leader_5_upright" ? 0.0 : 1.0;
  } else if (backend.scenario != "leader_hold") {
    master.translation().z() += .002;
  }
  if (backend.scenario == "leader_6_forward" || backend.scenario == "leader_5_backward" ||
      backend.scenario == "leader_6_waist_only") {
    goal.constrain_final_body_tilt = true;
    goal.final_body_tilt_deg = left ? -5.0 : 5.0;
    goal.whole_body_waist_only = backend.scenario == "leader_6_waist_only";
    if (backend.scenario == "leader_6_forward") goal.enable_collision_check = 1;
    if (backend.scenario == "leader_5_backward") {
      auto via = goal.target_pose;
      via.pose = motion_control_pkg::kinematics::isometryToPose(master);
      goal.via_poses.push_back(via);
    }
    master.translation().z() += .01;
  }
  if (backend.scenario=="leader_tilt") master.linear()=Eigen::AngleAxisd(.05,Eigen::Vector3d::UnitX())*master.linear();
  goal.target_pose.pose=motion_control_pkg::kinematics::isometryToPose(master);
  auto accepted=client->async_send_goal(goal);
  require(executor.spin_until_future_complete(accepted,3s)==rclcpp::FutureReturnCode::SUCCESS &&
          accepted.get()!=nullptr,"leader acceptance timeout");
  auto result=client->async_get_result(accepted.get());
  require(executor.spin_until_future_complete(result,12s)==rclcpp::FutureReturnCode::SUCCESS,"leader result timeout");
  const auto reply=result.get();
  const auto until=Time::clock::now()+1s;
  while(!whole.is_idle() && Time::clock::now()<until) std::this_thread::sleep_for(2ms);
  require(whole.is_idle() && backend.reservations==0,"leader resource leak");
  if (backend.scenario=="leader_tilt") {
    require(!reply.result->success && backend.dispatches==0,"sent samples for incompatible leader tilt");
  } else if (backend.scenario == "leader_6_waist_only") {
    require(!reply.result->success && backend.dispatches == 0 &&
            reply.result->error_message.find("cannot change the body tilt") != std::string::npos,
            "incompatible frozen legs dispatched");
  } else if (backend.scenario == "leader_6_measured_tilt") {
    require(!reply.result->success && backend.dispatches == 2 &&
            reply.result->left_final_distance_error_m < .003 && reply.result->right_final_distance_error_m < .003 &&
            reply.result->error_message.find("task_reached=0") != std::string::npos &&
            reply.result->error_message.find("measured body_link missed final tilt") != std::string::npos,
            "body not at angle but hands at goal: " + reply.result->error_message);
  } else if (backend.scenario=="leader_slip") {
    require(!reply.result->success && backend.canceled_children>0,"missed measured follower slip");
  } else {
    require(reply.result->success && reply.code==rclcpp_action::ResultCode::SUCCEEDED,reply.result->error_message);
    require(backend.dispatches==(goal.arm_id<=1 ? 1 : 2),"incorrect lower-body dispatch");
    require(reply.result->left_final_distance_error_m<.003 && reply.result->right_final_distance_error_m<.003,
            "leader or follower missed its measured goal");
    if (goal.constrain_final_body_tilt) {
      Eigen::Isometry3d body;
      require(backend.model->getFramePoseAtConfiguration("base_link", "body_link", backend.q, body), "body FK");
      const Eigen::Vector3d expected = Eigen::AngleAxisd(goal.final_body_tilt_deg * M_PI / 180.0,
          Eigen::Vector3d::UnitY()) * Eigen::Vector3d::UnitZ();
      const Eigen::Vector3d axis = body.rotation().col(2);
      const double error = std::atan2(axis.cross(expected).norm(), axis.dot(expected));
      require(error <= .002, "wrong body direction at end of rigid MoveP");
      std::cout << "Final tilt " << backend.scenario << " target_deg=" << goal.final_body_tilt_deg
                << " axis_error_deg=" << error * 180 / M_PI
                << " left_tcp_error_m=" << reply.result->left_final_distance_error_m
                << " right_tcp_error_m=" << reply.result->right_final_distance_error_m << std::endl;
    }
  }
  std::cout<<"PASS MoveP "<<backend.scenario<<" dispatches="<<backend.dispatches<<" "<<reply.result->error_message<<std::endl;
}

int main(int argc,char** argv) try {
  require(argc==2,"expected repository path");
  const std::string repo=argv[1];
  auto model=std::make_shared<MiracleMAlgo>(repo+"/src/onecube_robot_description/urdf/onecube_robot_description.urdf",repo+"/src");
  model->setCollisionCheckMode(0);
  RigidFixture fixture(*model,repo);
  auto initial=fixture.start;
  const auto& joints=model->getModel();
  initial[joints.joints[joints.getJointId("Joint2_R")].idx_q()]+=.1;
  rclcpp::init(0,nullptr);
  for (const std::vector<double>& invalid : std::vector<std::vector<double>>{
           {0.1, 0.1, 0.1}, {0.1, -0.1, 0.1, 0.2},
           {0.1, 0.1, std::numeric_limits<double>::quiet_NaN(), 0.2}}) {
    rclcpp::NodeOptions options;
    options.append_parameter_override("wbc_rigid_leader_lower_body_weights", invalid);
    auto node = std::make_shared<rclcpp::Node>("invalid_rigid_leg_weights", options);
    bool rejected = false;
    try {
      WholeBodyModule whole(node, model, nullptr, nullptr, "base_link", fixture.left_tool, fixture.right_tool);
    } catch (const std::invalid_argument& e) {
      rejected = std::string(e.what()).find("wbc_rigid_leader_lower_body_weights") != std::string::npos;
    }
    require(rejected, "invalid rigid leader leg/waist weights accepted");
  }
  unsigned cases=0;
  for(const std::string scenario:{"success","head_busy","stale_start","missing_start","moving_start","prepare_failure","start_changed","child_failure","arm_failure","grasp_violation","head_moved","stale_runtime","cancel","not_at_target","not_stopped",
      "leader_0","leader_1","leader_5","leader_6","leader_tilt","leader_slip","leader_hold",
      "leader_5_upright","leader_6_forward","leader_5_backward","leader_6_waist_only","leader_6_measured_tilt"}) {
    rclcpp::NodeOptions options;
    if (scenario == "leader_6_forward") {
      options.append_parameter_override("wbc_rigid_leader_lower_body_weights",
                                        std::vector<double>{0.8, 0.0725, 0.0725, 3.0});
    }
    auto node=std::make_shared<rclcpp::Node>("leg_rigid_offline_"+scenario, options);
    auto backend=std::make_shared<FakeLegBackend>(model,node,initial,scenario);
    if (scenario == "leader_5_upright")
      backend->q[backend->index("leg_joint3")] += 4 * M_PI / 180.0;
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
    WholeBodyModule whole(node,model,nullptr,nullptr,scenario.rfind("leader_6",0)==0 ? "body_link" : "base_link",fixture.left_tool,fixture.right_tool,backend);
    if (scenario.rfind("leader_",0)==0) {
      if (scenario=="leader_slip") backend->leader_id=0; // Joint2_R fault is on the follower.
      else if (scenario=="leader_tilt" || scenario=="leader_hold") backend->leader_id=1;
      else backend->leader_id=std::stoi(scenario.substr(7));
      exerciseLeaderAction(whole,*backend,fixture);
      safety->stop();installMotionSafety(nullptr);++cases;continue;
    }
    auto server=rclcpp_action::create_server<MoveJoints>(node,"/offline_leg_rigid",
      [](const auto&,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::ACCEPT;},
      [&](auto handle){whole.start_execution_move_joints(handle);});
    auto client=rclcpp_action::create_client<MoveJoints>(node,"/offline_leg_rigid");
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
    std::thread spin([&]{executor.spin();});
    const auto clean=[&] {executor.cancel();if(spin.joinable()) spin.join();safety->stop();installMotionSafety(nullptr);};
    try {
      require(client->wait_for_action_server(std::chrono::seconds(3)),"no local test action server");
      MoveJoints::Goal goal;goal.arm_id=4;goal.keep_grasp_rigid=true;goal.joint_name={"body_joint"};
      goal.position={scenario=="not_at_target"?.05:.01};goal.speed=.5;goal.timeout_ms=8000;
      auto accepted=client->async_send_goal(goal);
      require(accepted.wait_for(std::chrono::seconds(3))==std::future_status::ready,"goal acceptance timeout");
      auto handle=accepted.get();require(bool(handle),"test goal rejected");
      auto result=client->async_get_result(handle);
      if(scenario=="cancel") {
        const auto until=Time::clock::now()+std::chrono::seconds(3);
        while(backend->dispatches<2 && Time::clock::now()<until) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        auto canceled=client->async_cancel_goal(handle);
        require(canceled.wait_for(std::chrono::seconds(2))==std::future_status::ready,"cancel response timeout");
      }
      require(result.wait_for(std::chrono::seconds(10))==std::future_status::ready,"Action terminal timeout");
      const auto outcome=result.get();
      const auto until=Time::clock::now()+std::chrono::seconds(1);
      while(!whole.is_idle() && Time::clock::now()<until) std::this_thread::sleep_for(std::chrono::milliseconds(2));
      require(whole.is_idle() && backend->reservations==0,"leaked action resources");
      require(outcome.result->success==(scenario=="success"),"unexpected result: "+scenario+": "+outcome.result->error_message);
      if(scenario=="success") require(outcome.code==rclcpp_action::ResultCode::SUCCEEDED && backend->arm_start==backend->leg_start,"common start or success result missing");
      if(scenario=="cancel") require(outcome.code==rclcpp_action::ResultCode::CANCELED && backend->canceled_children==2,"children did not both cancel");
      if(scenario=="child_failure") require(backend->canceled_children>=1,"arm worker continued after leg failure");
      if(scenario=="arm_failure") require(backend->canceled_children>=1,"leg worker continued after arm failure");
      if(scenario=="grasp_violation" || scenario=="head_moved" || scenario=="stale_runtime")
        require(backend->canceled_children==2,"both workers must cancel on measured state fault");
      if(scenario=="head_busy" || scenario=="stale_start" || scenario=="missing_start" || scenario=="moving_start" || scenario=="prepare_failure" || scenario=="start_changed")
        require(backend->dispatches==0,"sent samples after pre-dispatch rejection");
      std::cout<<"PASS LEG Action "<<scenario<<" dispatches="<<backend->dispatches<<" result="<<outcome.result->error_message<<std::endl;
      clean();++cases;
    } catch(...) {clean();throw;}
  }
  rclcpp::shutdown();std::cout<<"TOTAL "<<cases<<" rigid Action cases PASS; simulated feedback only\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';if(rclcpp::ok()) rclcpp::shutdown();return 1;}
