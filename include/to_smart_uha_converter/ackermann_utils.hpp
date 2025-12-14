// ackermann_utils.hpp
#pragma once

#include <cmath>
#include <map>
#include <string>

namespace to_smart_uha_converter {
namespace utils {

using WheelMap = std::map<std::string, double>;

// WheelMap calc_front_wheels_angles(double ack_angle, double wb, double tw);
WheelMap calc_four_wheels_angles(double ack_angle, double wb, double tw);
WheelMap calc_four_wheels_speed(const WheelMap &steering_dict, double target_steering, double target_speed);
// double ack_based_two_wheels(const WheelMap &steer_dict, double wb, double tw);
double ack_based_four_wheels(const WheelMap &steer_dict, double wb, double tw);

} // namespace utils
} // namespace to_smart_uha_converter
