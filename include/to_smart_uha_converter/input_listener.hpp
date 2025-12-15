#pragma once

#include <memory>
#include "to_smart_uha_converter/cmd_state.hpp"

namespace to_smart_uha_converter
{

class IInputListener {
public:
    virtual ~IInputListener() = default;
    virtual const CmdState & get_state() const = 0;
    virtual void set_state(double lin_vel, double steer_ang) = 0;
};

template <typename MsgType>
class InputListener : public IInputListener {
public:
    // Use shared_ptr to const messages so callbacks match rclcpp expectations
    using MsgPtr = std::shared_ptr<const MsgType>;

    InputListener() = default;
    ~InputListener() override = default;

    // Return const reference to avoid copies
    const CmdState & get_state() const override { return cur_state; }

    void set_state(double lin_vel, double steer_ang) override {
        cur_state.linear_velocity = lin_vel;
        cur_state.ack_steering = steer_ang;
    }

    // Derived classes implement how to map a message to CmdState
    virtual void read_input_topic(const MsgPtr & msg) = 0;

protected:
    MsgPtr last_msg;
    CmdState cur_state;
};

} // namespace to_smart_uha_converter