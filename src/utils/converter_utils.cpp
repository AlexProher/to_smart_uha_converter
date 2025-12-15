#include <cstdio>
#include "to_smart_uha_converter/to_smart_uha_converter.hpp"
#include "to_smart_uha_converter/ackermann_utils.hpp"
#include "to_smart_uha_converter/input_listener.hpp"

to_smart_uha_converter::IInputListener * Converter::resolve_priority(){
    // For now prefer joystick input; return pointer to the handler instance
    return &this->joy_listener_;
}

void Converter::init_msgs(map<string, pure_ros2_msgs::msg::MotorCommand> * map_msg){
    for (const string & wheel : this->wheels){
        (*map_msg)[wheel] = pure_ros2_msgs::msg::MotorCommand();
    }
}

void Converter::set_steering_mode(){
    for (const string & wheel : this->wheels){
        steering_msgs_.at(wheel).mode = steering_mode_;
    }
}

void Converter::set_traction_mode(){
    for (const string & wheel : this->wheels){
        traction_msgs_.at(wheel).mode = traction_mode_;
    }
}

void Converter::set_steering_values(map<string, double> map_msg){
    for (const string & wheel : this->wheels){
        steering_msgs_[wheel].target = map_msg[wheel];
    }
}

void Converter::set_traction_values(map<string, double> map_msg){
    for (const string & wheel : this->wheels){
        traction_msgs_[wheel].target = map_msg[wheel];
    }
}

void Converter::set_enable_traction_value(){
    for (const string & wheel : this->wheels){
        traction_msgs_[wheel].enable = this->motor_enable_;
    }
}

void Converter::set_enable_steering_value(){
    for (const string & wheel : this->wheels){
        steering_msgs_[wheel].enable = this->motor_enable_;
    }
}

void Converter::publish_zeroes(){
    this->set_traction_values(empty_msg_);
    this->set_steering_values(empty_msg_);
    this->publish_traction_msgs();
    this->publish_steering_msgs();
}

void Converter::emergency_stop(){
    velocity_process_.cur_request_val = 0.0;
    steering_process_.cur_request_val = 0.0;
    this->smooth_value_change(this->velocity_process_, 3);
    this->smooth_value_change(this->steering_process_, 3);

    auto cur_ack_steering = to_smart_uha_converter::utils::calc_four_wheels_angles(this->steering_process_.last_set_val, this->wheel_base_, this->track_width_);
    auto cur_ack_traction = to_smart_uha_converter::utils::calc_four_wheels_speed(cur_ack_steering, this->steering_process_.last_set_val, this->velocity_process_.last_set_val);

    this->set_traction_values(cur_ack_traction);
    this->set_steering_values(cur_ack_steering);


    this->publish_traction_msgs();
    this->publish_steering_msgs();
}

void Converter::smooth_value_change(ProcessValue &pv, int inc = 1)
{
    // Apply small-deadband: tiny incoming requests around zero are treated as zero.
    // This helps avoid joystick/input noise causing oscillation around zero.
    double deadband = pv.inc_val * 0.5; // half an increment
    if (std::abs(pv.cur_request_val) <= deadband) {
        pv.cur_request_val = 0.0;
    }

    // If both the last set value and the request are very small, snap to zero
    if (std::abs(pv.last_set_val) <= 2*inc*pv.inc_val && pv.cur_request_val == 0.0) {
        pv.last_set_val = 0.0;
        return;
    }

    // desired delta to follow request
    double diff = pv.cur_request_val - pv.last_set_val;

    // If the remaining difference fits within one increment, set directly to avoid dithering
    if (std::abs(diff) <= pv.inc_val) {
        pv.last_set_val = pv.cur_request_val; // reached
    } else {
        pv.last_set_val += (diff > 0 ? pv.inc_val * inc : -pv.inc_val * inc);
    }

    // clamp by max_valid_val if > 0
    if (pv.max_valid_val > 0.0) {
        pv.last_set_val = std::max(-pv.max_valid_val, std::min(pv.last_set_val, pv.max_valid_val));
    }
}

