#pragma once

#include <cstdio>
#include <stdio.h>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "to_smart_uha_converter/cmd_state.hpp"
#include "to_smart_uha_converter/input_listener.hpp"
#include "to_smart_uha_converter/joy_listener.hpp"
#include "to_smart_uha_converter/twist_listener.hpp"
#include "to_smart_uha_converter/laser_listener.hpp"
#include "pure_ros2_msgs/msg/motor_command.hpp"
#include "pure_ros2_msgs/msg/motor_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std;

struct LaserSubscribers{
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr front {};
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr rear {};
};

struct WheelSubscribers{
    rclcpp::Subscription<pure_ros2_msgs::msg::MotorState>::SharedPtr front_right {};
    rclcpp::Subscription<pure_ros2_msgs::msg::MotorState>::SharedPtr front_left {};
    rclcpp::Subscription<pure_ros2_msgs::msg::MotorState>::SharedPtr rear_right {};
    rclcpp::Subscription<pure_ros2_msgs::msg::MotorState>::SharedPtr rear_left {};
};

struct WheelPublishers{
    rclcpp::Publisher<pure_ros2_msgs::msg::MotorCommand>::SharedPtr front_right {};
    rclcpp::Publisher<pure_ros2_msgs::msg::MotorCommand>::SharedPtr front_left {};
    rclcpp::Publisher<pure_ros2_msgs::msg::MotorCommand>::SharedPtr rear_right {};
    rclcpp::Publisher<pure_ros2_msgs::msg::MotorCommand>::SharedPtr rear_left {};
};

struct ProcessValue{
    double last_set_val {0.0};
    double max_valid_val {0.0};
    double cur_request_val {0.0};
    double inc_val {0.05};
};

class Converter : public rclcpp::Node, public std::enable_shared_from_this<Converter>{
    public:
        using SharedPtr = std::shared_ptr<Converter>;

        static SharedPtr create()
        {
            SharedPtr instance(new Converter());
            instance->self_ = instance;
            try{
                instance->post_init();  // Now it's safe to use shared_from_this

            } catch (const std::exception &e){
                RCLCPP_ERROR(instance->get_logger(), "Initialization failed: %s", e.what()); // If something gose wrong on the init stage
                instance.reset();                                                           // release a memory
                return nullptr;
            }
            return instance;
        }

        ~Converter() override
        {
            RCLCPP_INFO(this->get_logger(), "Converter destroyed");
        }
    private:
        Converter();
        std::weak_ptr<Converter> self_;

        void post_init();
        void init_subscribers();
        void init_publishers();
        void init_parameters();
        void init_timers();

        void smooth_value_change(ProcessValue &pv, int inc);
        void set_traction_mode();
        void set_traction_values(map<string, double> map_msg);
        void publish_traction_msgs();
        void set_steering_mode();
        void set_steering_values(map<string, double> map_msg);
        void publish_steering_msgs();
        void publish_zeroes();
        void emergency_stop();
        void set_enable_steering_value();
        void set_enable_traction_value();
        
        std::map <string, double> empty_msg_ ={{"fL", 0.0}, {"fR", 0.0}, {"rL", 0.0}, {"rR", 0.0}};

        void init_msgs(map<string, pure_ros2_msgs::msg::MotorCommand> * map_msg);
        to_smart_uha_converter::IInputListener * resolve_priority();

        std::string joy_topic_ = "/joy";
        double joy_acc_factor_ = 1.0;
        std::string twist_topic_ = "/key_vel";
        double max_lin_vel_ = 1.0;      // m/s
        double max_steer_angle_ = 1.5;  // rad
        int steering_mode_ = 0; // 0 - position, 1 - velocity, 2 - torque
        int traction_mode_ = 1; // 0 - position, 1 - velocity, 2 - torque
        int wheel_base_ = 1100;  //mm
        int track_width_ = 550; //mm
        bool was_enabled_ = false;
        bool is_emergency_ = false;
        int motor_enable_ = 0; 

        ProcessValue velocity_process_ = ProcessValue();
        ProcessValue steering_process_ = ProcessValue();

        pure_ros2_msgs::msg::MotorCommand steer_fL_msg; 
        pure_ros2_msgs::msg::MotorCommand steer_fR_msg; 
        pure_ros2_msgs::msg::MotorCommand steer_rL_msg; 
        pure_ros2_msgs::msg::MotorCommand steer_rR_msg; 

        pure_ros2_msgs::msg::MotorCommand traction_fL_msg; 
        pure_ros2_msgs::msg::MotorCommand traction_fR_msg; 
        pure_ros2_msgs::msg::MotorCommand traction_rL_msg; 
        pure_ros2_msgs::msg::MotorCommand traction_rR_msg; 

        std::map <string, pure_ros2_msgs::msg::MotorCommand> steering_msgs_ = {
            {"fL", steer_fL_msg},
            {"fR", steer_fR_msg},
            {"rL", steer_rL_msg},
            {"rR", steer_rR_msg}
        };

        std::map <string, pure_ros2_msgs::msg::MotorCommand> traction_msgs_ ={
            {"fL", traction_fL_msg},
            {"fR", traction_fR_msg},
            {"rL", traction_rL_msg},
            {"rR", traction_rR_msg}
        };

        rclcpp::Time node_start_time_;
        to_smart_uha_converter::JoyListener joy_listener_;
        to_smart_uha_converter::TwistListener twist_listener_;

        rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscription_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
        
        to_smart_uha_converter::LaserListener front_laser_;
        to_smart_uha_converter::LaserListener rear_laser_;

        // Here I want to create a structire to have an access for msgs of lasers by keys as dict
        
        std::string lasers[2] = {"front", "rear"};
            
        LaserSubscribers laser_subscribers_;

        // Here I want to have an access to values of each wheel states (steering and traction) using "dicrionary" titles
        
        void sub_state_callback(std::map <std::string, pure_ros2_msgs::msg::MotorState>  & dict,
            const std::string wheel,
            const pure_ros2_msgs::msg::MotorState::SharedPtr msg);

        std::string wheels[4] = {"fL", "fR", "rL", "rR"};

        void steer_fR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);
        void steer_fL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);
        void steer_rL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);
        void steer_rR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);

        void traction_fR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);
        void traction_fL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);
        void traction_rL_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);
        void traction_rR_callback(const pure_ros2_msgs::msg::MotorState::SharedPtr msg);

        WheelSubscribers steering_subscribers_;
        WheelPublishers steering_publishers_;

        WheelSubscribers traction_subscribers_;
        WheelPublishers traction_publishers_;
        
        std::map <std::string, pure_ros2_msgs::msg::MotorState> steering_sub_dict_;
        std::map <std::string, rclcpp::Publisher<pure_ros2_msgs::msg::MotorCommand>::SharedPtr> steering_pub_dict_;
        std::map <std::string, pure_ros2_msgs::msg::MotorState> traction_sub_dict_; 
        std::map <std::string, rclcpp::Publisher<pure_ros2_msgs::msg::MotorCommand>::SharedPtr> traction_pub_dict_;
        
        std::map <std::string, double> traction_val_to_pub_dict_;
        std::map <std::string, double> steer_val_to_pub_dict_;

        rclcpp::TimerBase::SharedPtr pub_timer_;
        void pub_timer_callback();
};