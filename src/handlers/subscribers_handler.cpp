#include <cstdio>
#include "to_smart_uha_converter/to_smart_uha_converter.hpp"

void Converter::init_subscribers(){

  joy_subscription_ = this->create_subscription<sensor_msgs::msg::Joy>(
    this->joy_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&to_smart_uha_converter::JoyListener::read_input_topic, &this->joy_listener_, std::placeholders::_1)
  );

  twist_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
    this->twist_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&to_smart_uha_converter::TwistListener::read_input_topic, &this->twist_listener_, std::placeholders::_1)
  );

  // laser subscribers

  laser_subscribers_.front = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/front_laser/scan",
    rclcpp::SensorDataQoS(),
    std::bind(&to_smart_uha_converter::LaserListener::read_input_topic, &this->front_laser_, std::placeholders::_1)
  );

  laser_subscribers_.rear = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/rear_laser/scan",
    rclcpp::SensorDataQoS(),
    std::bind(&to_smart_uha_converter::LaserListener::read_input_topic, &this->rear_laser_, std::placeholders::_1)
  );

  // steering state subscribers

  steering_subscribers_.front_right = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/front_right_steer/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::steer_fR_callback, this, std::placeholders::_1)
  );

  steering_subscribers_.front_left = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/front_left_steer/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::steer_fL_callback, this, std::placeholders::_1)
  );

  steering_subscribers_.rear_right = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/rear_right_steer/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::steer_rR_callback, this, std::placeholders::_1)
  );

  steering_subscribers_.rear_left = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/rear_left_steer/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::steer_rL_callback, this, std::placeholders::_1)
  );

  // traction state subscribers

  traction_subscribers_.front_right = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/front_right_traction/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::traction_fR_callback, this, std::placeholders::_1)
  );

  traction_subscribers_.front_left = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/front_left_traction/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::traction_fL_callback, this, std::placeholders::_1)
  );

  traction_subscribers_.rear_right = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/rear_right_traction/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::traction_rR_callback, this, std::placeholders::_1)
  );

  traction_subscribers_.rear_left = this->create_subscription<pure_ros2_msgs::msg::MotorState>(
    "/rear_left_traction/state",
    rclcpp::SensorDataQoS(),
    std::bind(&Converter::traction_rL_callback, this, std::placeholders::_1)
  );
}

//
// Wheel subscribers
//

void Converter::sub_state_callback(std::map <std::string, pure_ros2_msgs::msg::MotorState> & dict, const std::string wheel, const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  dict[wheel] = *msg;
}
// Steering state callbacks

void Converter::steer_fL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(steering_sub_dict_, "fL", msg);
}

void Converter::steer_fR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(steering_sub_dict_, "fR", msg);
}

void Converter::steer_rL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(steering_sub_dict_, "rL", msg);
}

void Converter::steer_rR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(steering_sub_dict_, "rR", msg);
}

// Traction state callbacks

void Converter::traction_fL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(traction_sub_dict_, "fL", msg);
}

void Converter::traction_fR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(traction_sub_dict_, "fR", msg);
}

void Converter::traction_rL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(traction_sub_dict_, "rL", msg);
}

void Converter::traction_rR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg){
  sub_state_callback(traction_sub_dict_, "rR", msg);
}