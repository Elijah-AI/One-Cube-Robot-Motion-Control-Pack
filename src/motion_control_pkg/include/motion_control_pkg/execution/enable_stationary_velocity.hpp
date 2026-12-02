#pragma once
#include <cstdint>
#include <string>

namespace motion_control_pkg::execution {
constexpr double kLegEnableStationaryVelocity = 0.02;
constexpr double kDefaultEnableStationaryVelocity = 0.01;

// Zero-based EtherCAT motor IDs 29, 28, 27 are leg J1-J3. ID 26 is the waist.
inline double enableStationaryVelocity(std::uint16_t id) {
  return id >= 27 && id <= 29 ? kLegEnableStationaryVelocity : kDefaultEnableStationaryVelocity;
}
inline double enableStationaryVelocity(const std::string& joint) {
  return joint == "leg_joint1" || joint == "leg_joint2" || joint == "leg_joint3"
             ? kLegEnableStationaryVelocity : kDefaultEnableStationaryVelocity;
}
}  // namespace motion_control_pkg::execution
