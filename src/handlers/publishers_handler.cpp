#include <cstdio>
#include "to_smart_uha_converter/to_smart_uha_converter.hpp"

void Converter::init_publishers(){

    // traction publishers

    traction_publishers_.front_left = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/front_left_traction/command", 10);

    traction_publishers_.front_right = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/front_right_traction/command", 10);

    traction_publishers_.rear_left = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/rear_left_traction/command", 10);

    traction_publishers_.rear_right = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/rear_right_traction/command", 10);

    // steering publishers

    steering_publishers_.front_left = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/front_left_steer/command", 10);

    steering_publishers_.front_right = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/front_right_steer/command", 10);

    steering_publishers_.rear_left = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/rear_left_steer/command", 10);

    steering_publishers_.rear_right = this->create_publisher<pure_ros2_msgs::msg::MotorCommand>(
        "/rear_right_steer/command", 10);

    // Populate traction publisher dictionary
    traction_pub_dict_["fL"] = traction_publishers_.front_left;
    traction_pub_dict_["fR"] = traction_publishers_.front_right;
    traction_pub_dict_["rL"] = traction_publishers_.rear_left;
    traction_pub_dict_["rR"] = traction_publishers_.rear_right;

    // Populate steering publisher dictionary
    steering_pub_dict_["fL"] = steering_publishers_.front_left;
    steering_pub_dict_["fR"] = steering_publishers_.front_right;
    steering_pub_dict_["rL"] = steering_publishers_.rear_left;
    steering_pub_dict_["rR"] = steering_publishers_.rear_right;

}

void Converter::publish_traction_msgs(){
    for (const string & wheel : this->wheels){
        // RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", wheel);
        traction_pub_dict_.at(wheel)->publish(traction_msgs_.at(wheel)); // SOME problem with publisher
    }
}

void Converter::publish_steering_msgs(){
    for (const string & wheel : this->wheels){
        steering_pub_dict_.at(wheel)->publish(steering_msgs_.at(wheel));
    }
}