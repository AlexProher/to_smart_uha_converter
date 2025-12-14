#pragma once

namespace to_smart_uha_converter
{
struct CmdState {
    double linear_velocity{0.0};
    double ack_steering{0.0};
    bool release_breaks{false};
    bool god_mode{false};
};

} // namespace to_smart_uha_converter
