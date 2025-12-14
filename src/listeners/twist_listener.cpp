#include <cstdio>
#include "to_smart_uha_converter/twist_listener.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cmath>

namespace to_smart_uha_converter
{

void TwistListener::read_input_topic(const MsgPtr & msg)
{
    if (!msg) {
        return;
    }
    // Map a Twist message to internal CmdState (linear.x -> linear_velocity, angular.z -> ack_steering)
    cur_state.linear_velocity = msg->linear.x;
    cur_state.ack_steering = msg->angular.z;
    // stop could be determined by small velocities
    cur_state.release_breaks = (std::abs(msg->linear.x) < 1e-3 && std::abs(msg->angular.z) < 1e-3);
}

} // namespace to_smart_uha_converter
