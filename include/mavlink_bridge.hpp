#pragma once

#include <rclcpp/rclcpp.hpp>

namespace mavlink_bridge
{

class MavlinkBridge : public rclcpp::Node
{
public:
    MavlinkBridge() : rclcpp::Node("mavlink_bridge")
    {
    }
};

}
