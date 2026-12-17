#pragma once

#include <mavlink_connection.hpp>
#include <mavlink_telemetry.hpp>
#include <mavlink_timesync.hpp>

#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <memory>
#include <vector>

namespace mavlink_bridge
{

class MavlinkBridge : public rclcpp::Node
{
public:
    MavlinkBridge() : rclcpp::Node("mavlink_bridge")
    {
        if (!declare_parameter<bool>("mavlink_bridge.enabled", false))
        {
            RCLCPP_INFO(get_logger(), "disabled");
            return;
        }

        _connection = std::make_shared<MavlinkConnection>();
        _timesync = std::make_shared<MavlinkTimesync>(_connection);
        _telemetry = std::make_shared<MavlinkTelemetry>(_connection);

        _connection->subscribe([this](const mavlink::mavlink_message_t& message, int64_t received) { _telemetry->receive(message, received); });
        _timesync->subscribe([this](const ClockOffset& clock_offset) { _telemetry->setClockOffset(clock_offset); });
        _connection->connect();
    }

    ~MavlinkBridge() override
    {
        if (_connection)
        {
            _connection->close();
        }
    }

    std::vector<rclcpp::Node::SharedPtr> children() const
    {
        if (!_connection)
        {
            return {};
        }

        return {_connection, _timesync, _telemetry};
    }

private:
    std::shared_ptr<MavlinkConnection> _connection;
    std::shared_ptr<MavlinkTimesync> _timesync;
    std::shared_ptr<MavlinkTelemetry> _telemetry;
};

}
