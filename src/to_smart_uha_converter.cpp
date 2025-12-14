#include <cstdio>
#include "to_smart_uha_converter/to_smart_uha_converter.hpp"
#include "to_smart_uha_converter/twist_listener.hpp"
#include "to_smart_uha_converter/joy_listener.hpp"
#include "to_smart_uha_converter/laser_listener.hpp"

Converter::Converter() : Node("converter_node", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
{

  node_start_time_ = this->now();

}

void Converter::post_init(){
  this->init_parameters();

  this->joy_listener_ = to_smart_uha_converter::JoyListener();
  this->joy_listener_.set_acc_factor(this->joy_acc_factor_);
  this->twist_listener_ = to_smart_uha_converter::TwistListener();

  this->front_laser_ = to_smart_uha_converter::LaserListener();
  this->rear_laser_ = to_smart_uha_converter::LaserListener();

  this->init_msgs(&steering_msgs_);
  this->init_msgs(&traction_msgs_);

  this->set_traction_mode();
  this->set_steering_mode();

  this->init_subscribers();
  this->init_publishers();
  this->init_timers();

}



int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = Converter::create();
  rclcpp::spin(node);
  rclcpp::shutdown();
  node.reset(); // Call destructor of the node explicitly
  return 0;

}
