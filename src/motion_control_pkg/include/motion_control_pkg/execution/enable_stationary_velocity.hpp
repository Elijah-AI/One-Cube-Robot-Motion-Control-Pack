#pragma once
#include <cstdint>
#include <string>

namespace motion_control_pkg::execution {
constexpr double kBodyStationaryVelocity = 0.04;
constexpr double kDefaultEnableStationaryVelocity = 0.01;

// Zero-based EtherCAT motor IDs 29, 28, 27 are leg J1-J3. ID 26 is the waist and IDs 30-31 are the head.
inline double enableStationaryVelocity(std::uint16_t id) {
  return id >= 26 && id <= 31 ? kBodyStationaryVelocity : kDefaultEnableStationaryVelocity;
}
inline double stationaryVelocityLimit(const std::string& joint, double other_axis_limit) {
  return joint == "leg_joint1" || joint == "leg_joint2" || joint == "leg_joint3"
             || joint == "body_joint" || joint == "head_yaw_joint" || joint == "head_pitch_joint"
             ? kBodyStationaryVelocity : other_axis_limit;
}
inline double enableStationaryVelocity(const std::string& joint) {
  return stationaryVelocityLimit(joint, kDefaultEnableStationaryVelocity);
}
}  // namespace motion_control_pkg::execution
