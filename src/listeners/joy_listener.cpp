
#include <cstdio>
#include "to_smart_uha_converter/joy_listener.hpp"
#include "rclcpp/rclcpp.hpp"

namespace to_smart_uha_converter
{

void JoyListener::read_input_topic(const MsgPtr & msg)
{
	if (!msg) {
		return;
	}
	// Example: map first axis/buttons to internal state (user should customize)
	if (!msg->buttons.empty()) {
		cur_state.release_breaks = !(msg->buttons[5] == 0);
	}
	if (!msg->buttons.empty()) {
		cur_state.god_mode = !(msg->buttons[4] == 0);
	}
	if (!msg->axes.empty()) {
		// LT button
		cur_state.linear_velocity += ((msg->axes[2] - 1.0) * 0.1)*acc_factor_;
		// RT button
		cur_state.linear_velocity -= ((msg->axes[5] - 1.0) * 0.1)*acc_factor_;
		// left axes
		cur_state.ack_steering = msg->axes[0] * 2;
	}
}

} // namespace to_smart_uha_converter

