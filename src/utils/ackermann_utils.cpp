// ackermann_utils.cpp
#include "to_smart_uha_converter/ackermann_utils.hpp"

#include <algorithm>
#include <numeric>

namespace to_smart_uha_converter {
namespace utils {

WheelMap calc_four_wheels_angles(double ack_angle, double wb, double tw) {
	// Python implementation divided wb by 2 first
	double wb_half = wb / 2.0;
	double tg_ack = std::tan(ack_angle);

	double fL = std::atan(wb_half * tg_ack / (wb_half - 0.5 * tw * tg_ack));
	double fR = std::atan(wb_half * tg_ack / (wb_half + 0.5 * tw * tg_ack));
	double rL = -fL;
	double rR = -fR;

	return {{"fL", fL}, {"fR", fR}, {"rL", rL}, {"rR", rR}};
}

WheelMap calc_four_wheels_speed(const WheelMap &steering_dict, double target_steering, double target_speed) {
	WheelMap out{{"fL", target_speed}, {"fR", target_speed}, {"rL", target_speed}, {"rR", target_speed}};
	const double eps = 1e-8;
	double denom = std::sin(target_steering);
	if (std::fabs(denom) < eps) {
		// fallback to equal speeds
		return out;
	}

	try {
		double fR = steering_dict.at("fR");
		double fL = steering_dict.at("fL");
		double speed_right = target_speed * std::sin(fR) / denom;
		double speed_left = target_speed * std::sin(fL) / denom;
		out["fR"] = speed_right;
		out["fL"] = speed_left;
		out["rR"] = speed_right;
		out["rL"] = speed_left;
	} catch (const std::exception &) {
		// keep defaults
	}
	return out;
}

double ack_based_four_wheels(const WheelMap &steer_dict, double wb, double tw) {
	double wb_half = wb / 2.0;

	double tg_ack_fl = std::tan(steer_dict.at("fL"));
	double tg_ack_fr = std::tan(steer_dict.at("fR"));
	double tg_ack_rl = std::tan(-steer_dict.at("rL"));
	double tg_ack_rr = std::tan(-steer_dict.at("rR"));

	double a_fl = std::atan(wb_half * tg_ack_fl / (wb_half + 0.5 * tw * tg_ack_fl));
	double a_fr = std::atan(wb_half * tg_ack_fr / (wb_half - 0.5 * tw * tg_ack_fr));
	double a_rl = std::atan(wb_half * tg_ack_rl / (wb_half + 0.5 * tw * tg_ack_rl));
	double a_rr = std::atan(wb_half * tg_ack_rr / (wb_half - 0.5 * tw * tg_ack_rr));

	return (a_fl + a_fr + a_rl + a_rr) / 4.0;
}

// WheelMap calc_front_wheels_angles(double ack_angle, double wb, double tw) {
// 	// tg_ack = tan(ack_angle)
// 	double tg_ack = std::tan(ack_angle);

// 	double fL = std::atan(wb * tg_ack / (wb + 0.5 * tw * tg_ack));
// 	double fR = std::atan(wb * tg_ack / (wb - 0.5 * tw * tg_ack));

// 	return {{"fL", fL}, {"fR", fR}};
// }

// double ack_based_two_wheels(const WheelMap &steer_dict, double wb, double tw) {
// 	double tg_ack_l = std::tan(steeSr_dict.at("fL"));
// 	double tg_ack_r = std::tan(steer_dict.at("fR"));

// 	double left = std::atan(wb * tg_ack_l / (wb - 0.5 * tw * tg_ack_l));
// 	double right = std::atan(wb * tg_ack_r / (wb + 0.5 * tw * tg_ack_r));

// 	return 0.5 * (left + right);
// }

} // namespace utils
} // namespace to_smart_uha_converter
