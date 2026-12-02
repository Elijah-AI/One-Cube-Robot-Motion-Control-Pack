#pragma once
#include "motion_control_pkg/miracle_m_algo.hpp"
#include <stdexcept>

// Offline example using tool transforms recorded in the GX12-01 site YAML.
// The synthetic arm posture produces unequal TCP heights and tilted tools.
struct RigidFixture {
  Eigen::Isometry3d left_tool=Eigen::Isometry3d::Identity();
  Eigen::Isometry3d right_tool=Eigen::Isometry3d::Identity();
  std::vector<double> start;
  explicit RigidFixture(MiracleMAlgo& model) {
    left_tool.translation()<<0.,.110,.102;
    right_tool.translation()<<0.,-.110,.102;
    left_tool.linear()=Eigen::Quaterniond(.5,.5,-.5,.5).toRotationMatrix();
    right_tool.linear()=Eigen::Quaterniond(-.5,.5,.5,.5).toRotationMatrix();
    if(model.updateChainJointsAngle("left_arm",{
       .80,-.71,.53,-.95,-.37,-.16,-.34})!=0 ||
       model.updateChainJointsAngle("right_arm",{
       -.57,-.86,-.58,-.87,.70,.035,.57})!=0 ||
       !model.getFullJointState(start)) throw std::runtime_error("invalid rigid grasp fixture");
  }
};
