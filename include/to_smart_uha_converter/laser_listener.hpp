#pragma once

#include <cstdio>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "to_smart_uha_converter/input_listener.hpp"

namespace to_smart_uha_converter
{

class LaserListener : public InputListener<sensor_msgs::msg::LaserScan> {
public:
    using Base = InputListener<sensor_msgs::msg::LaserScan>;
    using Msg = sensor_msgs::msg::LaserScan;
    using MsgPtr = typename Base::MsgPtr;

    void read_input_topic(const MsgPtr & msg) override;
    bool check_obstacles();
};

} // namespace to_smart_uha_converter