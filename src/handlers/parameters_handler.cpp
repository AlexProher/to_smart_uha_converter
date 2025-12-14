#include <cstdio>
#include "to_smart_uha_converter/to_smart_uha_converter.hpp"

void Converter::init_parameters(){
  // reset parameters which is taken from config file

  joy_topic_ = this->get_parameter("joy_topic").as_string();
  RCLCPP_INFO(this->get_logger(), "Joy topic is set to: %s", joy_topic_.c_str());

  joy_acc_factor_ = this->get_parameter("joy_acc_factor").as_double();
  RCLCPP_INFO(this->get_logger(), "Joy acc factor is set to: %f", joy_acc_factor_);

  twist_topic_ = this->get_parameter("twist_topic").as_string();
  RCLCPP_INFO(this->get_logger(), "Twist topic is set to: %s", twist_topic_.c_str());

  max_lin_vel_ = this->get_parameter("max_lin_vel").as_double();
  RCLCPP_INFO(this->get_logger(), "Max linear velocity set to: %f", max_lin_vel_);
  this->velocity_process_.max_valid_val = max_lin_vel_;

  max_steer_angle_ = this->get_parameter("max_steer_angle").as_double();
  RCLCPP_INFO(this->get_logger(), "Max ackermann ster angle is set to: %f", max_steer_angle_);
  this->steering_process_.max_valid_val = max_steer_angle_;
  
  wheel_base_ = this->get_parameter("wheel_base").as_int();
  RCLCPP_INFO(this->get_logger(), "Wheel base is set to: %d", wheel_base_);

  track_width_ = this->get_parameter("track_width").as_int();
  RCLCPP_INFO(this->get_logger(), "Track width is set to: %d", track_width_);
  
  steering_mode_ = this->get_parameter("steering_mode").as_int();
  RCLCPP_INFO(this->get_logger(), "Steering mode is set to: %d", steering_mode_);

  traction_mode_ = this->get_parameter("traction_mode").as_int();
  RCLCPP_INFO(this->get_logger(), "Traction mode is set to: %d", traction_mode_);
}
