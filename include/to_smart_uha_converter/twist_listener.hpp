#pragma once

#include <cstdio>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "to_smart_uha_converter/input_listener.hpp"

namespace to_smart_uha_converter
{

class TwistListener : public InputListener<geometry_msgs::msg::Twist> {
public:
    using Msg = geometry_msgs::msg::Twist;
    using Base = InputListener<Msg>;
    using MsgPtr = typename Base::MsgPtr;

    void read_input_topic(const MsgPtr & msg) override;
};

} // namespace to_smart_uha_converter