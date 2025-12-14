#pragma once

#include <cstdio>
#include "sensor_msgs/msg/joy.hpp"
#include "to_smart_uha_converter/input_listener.hpp"

namespace to_smart_uha_converter
{

class JoyListener : public InputListener<sensor_msgs::msg::Joy> {
public:
    using Base = InputListener<sensor_msgs::msg::Joy>;
    using Msg = sensor_msgs::msg::Joy;
    using MsgPtr = typename Base::MsgPtr;
    void set_acc_factor(double val){
        acc_factor_ = val;
    };

    void read_input_topic(const MsgPtr & msg) override;
private:
    double acc_factor_ = 1.0;
};

} // namespace to_smart_uha_converter