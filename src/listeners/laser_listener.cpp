
#include <cstdio>
#include "to_smart_uha_converter/laser_listener.hpp"
#include "rclcpp/rclcpp.hpp"

namespace to_smart_uha_converter
{

void LaserListener::read_input_topic(const MsgPtr & msg){
	if (!msg) {
		return;
	}
	last_msg = msg;
}

bool LaserListener::check_obstacles(){
	//TODO need to check that there are no obstacles
	return (false);
}

} // namespace to_smart_uha_converter
