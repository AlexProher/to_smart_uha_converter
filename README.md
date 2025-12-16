# to_smart_uha_converter

The ROS2 "to_smart_uha_converter" Pkg is devoted to distribution teleoperation cmd to the 4WD robot with all independent steering and traction wheels. The steering and traction values for each wheel are calculated using ackermann approximation with a center of rotation at the center of the robot.

# Configuration:

The pkg is configurable using ./config/converter_config.yaml
 - `joy_topic`: "/joy" - the topic for subscription of joy_listener
 - `joy_acc_factor`: 0.1 - factor of multiplication of incoming values from the joy_topic
 - `twist_topic`: "/key_teleop" - the topic for subscription of twist_listener
 - `max_lin_vel`: 1.0 - max allowed linear velocity m/s
 - `max_steer_angle`: 0.7 - max allowed steering angle (for ackermann approx)
 - `steering_mode`: 0 - 0 - position, 1 - velocity
 - `traction_mode`: 2 - 0 - position, 1 - velocity, 2 - torque
 - `wheel_base`: 1100 - distance between front and rear wheel mm
 - `track_width`: 550 - distance between left and right wheel

# MSGs

The pkg consider custom msgs MotorCommand and MorotState the same for steering and traction:
 - MotorState
```
uint8 status
uint8 mode
float32 target
float32 position
float32 speed
float32 torque
```

 - MotorCommand
```
bool enable
uint8 mode
float32 target
```
# Launch

The node with given configuration can be launched using
```bash
ros2 launch to_smart_uha_converter converter.launch.py
```
