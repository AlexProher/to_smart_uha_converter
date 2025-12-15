#include <cstdio>
#include "to_smart_uha_converter/to_smart_uha_converter.hpp"
#include "to_smart_uha_converter/ackermann_utils.hpp"
#include "to_smart_uha_converter/input_listener.hpp"

struct Conditions{
    bool is_obstacles {false};
    bool allow_to_publish {false};
    bool is_god_mode {false}; // in case you don't care about obstacles
};

void Converter::init_timers(){

    pub_timer_ = this->create_wall_timer(50ms, std::bind(&Converter::pub_timer_callback, this));

}

void Converter::pub_timer_callback(){
    
    Conditions cur_conditoins;

    auto prior_listener = this->resolve_priority();

    this->velocity_process_.cur_request_val = prior_listener->get_state().linear_velocity;
    this->steering_process_.cur_request_val = prior_listener->get_state().ack_steering;

    RCLCPP_INFO(this->get_logger(), "CUR_REQ steer init - %f", this->steering_process_.cur_request_val);

    cur_conditoins.allow_to_publish = prior_listener->get_state().release_breaks;

    // check limits for requested values

    RCLCPP_INFO(this->get_logger(), "CUR_REQ vel cur - %f", this->velocity_process_.cur_request_val);
    RCLCPP_INFO(this->get_logger(), "CUR_REQ vel last_set - %f", this->velocity_process_.last_set_val);
    this->velocity_process_.cur_request_val = abs(this->velocity_process_.cur_request_val)<=this->max_lin_vel_ ? this->velocity_process_.cur_request_val : max_lin_vel_*copysign(1.0, this->velocity_process_.cur_request_val);
    this->steering_process_.cur_request_val = abs(this->steering_process_.cur_request_val)<=this->max_steer_angle_ ? this->steering_process_.cur_request_val : max_steer_angle_*copysign(1.0, this->steering_process_.cur_request_val);
    
    // Check if the emergency breaking mode activated
    if (this->is_emergency_){
        this->emergency_stop();
        if (this->velocity_process_.last_set_val==0.0)
        {
            this->is_emergency_ = false;
            prior_listener->set_state(0.0, 0.0);
        }
        return;
    }
    
    // check allow to publish, if it is allowed than release breaks
    if (cur_conditoins.allow_to_publish)
    {
        this->motor_enable_ = 1; // this value on the front left wheel of steering msg release breaks of all wheels of the robot
        this->set_enable_steering_value();
        this->set_enable_traction_value();
        this->was_enabled_ = true;
        this->is_emergency_ = false;
    }
    else
    {   if(this->was_enabled_)
        {
            this->is_emergency_ = true;
            this->was_enabled_ = false;
            return;
        }

        this->motor_enable_ = 0; // this value hold breaks of all wheels of the robot
        this->set_enable_steering_value();
        this->set_enable_traction_value();
        this->publish_zeroes();
        return;
    }
    
    if (this->velocity_process_.cur_request_val == 0.0 && 
        this->steering_process_.cur_request_val == 0.0 && 
        this->velocity_process_.last_set_val == 0.0 && 
        this->steering_process_.last_set_val == 0.0)
    {
        // If requested velocity and already setted velocity are zero
        // there is no reason to calculate anything and empty msgs can be sent
        this->publish_zeroes();
        return;
    }

    // check obstacles in the side of potentios move
    
    if (!cur_conditoins.is_god_mode)
    {
        // if god_mode isn't active
        cur_conditoins.is_obstacles = this->velocity_process_.cur_request_val>0 ? this->front_laser_.check_obstacles() : this->rear_laser_.check_obstacles();
        if (cur_conditoins.is_obstacles)
        {
            this->publish_zeroes();
            return;
        }
    }

    // Apply smoothing: incrementally move from last_set_val towards cur_request_val
    this->smooth_value_change(this->velocity_process_, 1);
    this->smooth_value_change(this->steering_process_, 1);

    auto cur_ack_steering = to_smart_uha_converter::utils::calc_four_wheels_angles(this->steering_process_.last_set_val, this->wheel_base_, this->track_width_);
    auto cur_ack_traction = to_smart_uha_converter::utils::calc_four_wheels_speed(cur_ack_steering, this->steering_process_.last_set_val, this->velocity_process_.last_set_val);

    this->set_traction_values(cur_ack_traction);
    this->set_steering_values(cur_ack_steering);


    this->publish_traction_msgs();
    this->publish_steering_msgs();

}