#pragma once

#include <mavlink_connection.hpp>
#include <time_sync.hpp>

#include <ifc_msgs/msg/autopilot_attitude.hpp>
#include <ifc_msgs/msg/autopilot_global_position.hpp>
#include <ifc_msgs/msg/autopilot_local_position.hpp>
#include <ifc_msgs/msg/autopilot_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <utility>

namespace mavlink_bridge
{

class MavlinkTelemetry : public rclcpp::Node
{
    using AttitudeQuaternion = mavlink::common::msg::ATTITUDE_QUATERNION;
    using CommandLong = mavlink::common::msg::COMMAND_LONG;
    using GlobalPositionInt = mavlink::standard::msg::GLOBAL_POSITION_INT;
    using GpsGlobalOrigin = mavlink::common::msg::GPS_GLOBAL_ORIGIN;
    using Heartbeat = mavlink::minimal::msg::HEARTBEAT;
    using LocalPositionNed = mavlink::common::msg::LOCAL_POSITION_NED;

public:
    explicit MavlinkTelemetry(std::shared_ptr<MavlinkConnection> connection)
        : rclcpp::Node("mavlink_telemetry"),
          _connection(std::move(connection))
    {
        _attitude_publisher = create_publisher<ifc_msgs::msg::AutopilotAttitude>("/mavlink_bridge/attitude", 10);
        _local_position_publisher = create_publisher<ifc_msgs::msg::AutopilotLocalPosition>("/mavlink_bridge/local_position", 10);
        _global_position_publisher = create_publisher<ifc_msgs::msg::AutopilotGlobalPosition>("/mavlink_bridge/global_position", 10);
        _status_publisher = create_publisher<ifc_msgs::msg::AutopilotStatus>("/mavlink_bridge/status", 10);
        _origin_timer = create_wall_timer(std::chrono::seconds(1), [this] { requestOrigin(); });
    }

    void setClockOffset(const ClockOffset& clock_offset)
    {
        _clock_offset = clock_offset;
    }

    void receive(const mavlink::mavlink_message_t& message, int64_t received)
    {
        if (message.msgid == GpsGlobalOrigin::MSG_ID)
        {
            origin(MavlinkConnection::decode<GpsGlobalOrigin>(message));
            return;
        }

        if (!_clock_offset)
        {
            return;
        }

        switch (message.msgid)
        {
            case Heartbeat::MSG_ID:
                heartbeat(MavlinkConnection::decode<Heartbeat>(message), received);
                break;

            case AttitudeQuaternion::MSG_ID:
                attitude(MavlinkConnection::decode<AttitudeQuaternion>(message), received);
                break;

            case LocalPositionNed::MSG_ID:
                localPosition(MavlinkConnection::decode<LocalPositionNed>(message), received);
                break;

            case GlobalPositionInt::MSG_ID:
                globalPosition(MavlinkConnection::decode<GlobalPositionInt>(message), received);
                break;

            default:
                break;
        }
    }

private:
    std::shared_ptr<MavlinkConnection> _connection;
    std::optional<ClockOffset> _clock_offset;

    std::atomic<bool> _has_origin = false;
    rclcpp::TimerBase::SharedPtr _origin_timer;
    double _ref_lat = std::numeric_limits<double>::quiet_NaN();
    double _ref_lon = std::numeric_limits<double>::quiet_NaN();
    float _ref_alt = std::numeric_limits<float>::quiet_NaN();

    rclcpp::Publisher<ifc_msgs::msg::AutopilotAttitude>::SharedPtr _attitude_publisher;
    rclcpp::Publisher<ifc_msgs::msg::AutopilotLocalPosition>::SharedPtr _local_position_publisher;
    rclcpp::Publisher<ifc_msgs::msg::AutopilotGlobalPosition>::SharedPtr _global_position_publisher;
    rclcpp::Publisher<ifc_msgs::msg::AutopilotStatus>::SharedPtr _status_publisher;

    void requestOrigin()
    {
        if (_has_origin)
        {
            _origin_timer->cancel();
            return;
        }

        CommandLong command{};
        command.target_system = _connection->systemId();
        command.target_component = _connection->componentId();
        command.command = static_cast<uint16_t>(mavlink::common::MAV_CMD::REQUEST_MESSAGE);
        command.param1 = static_cast<float>(GpsGlobalOrigin::MSG_ID);
        _connection->send(command);
    }

    rclcpp::Time stamp(uint32_t time_boot_ms, int64_t received) const
    {
        return rclcpp::Time(static_cast<int64_t>(time_boot_ms) * 1'000'000 + _clock_offset->at(received));
    }

    void heartbeat(const Heartbeat& heartbeat, int64_t received)
    {
        ifc_msgs::msg::AutopilotStatus status;
        status.header.stamp = rclcpp::Time(received);
        status.offset = _clock_offset->at(received);
        status.last_heartbeat = rclcpp::Time(received);
        status.armed = (heartbeat.base_mode & static_cast<uint8_t>(mavlink::minimal::MAV_MODE_FLAG::SAFETY_ARMED)) != 0;
        _status_publisher->publish(status);
    }

    void attitude(const AttitudeQuaternion& attitude, int64_t received)
    {
        ifc_msgs::msg::AutopilotAttitude output;
        output.header.stamp = stamp(attitude.time_boot_ms, received);
        output.q = {attitude.q2, attitude.q3, attitude.q4, attitude.q1};
        output.angular_velocity = {attitude.rollspeed, attitude.pitchspeed, attitude.yawspeed};
        _attitude_publisher->publish(output);
    }

    void localPosition(const LocalPositionNed& position, int64_t received)
    {
        ifc_msgs::msg::AutopilotLocalPosition output;
        output.header.stamp = stamp(position.time_boot_ms, received);
        output.position = {position.x, position.y, position.z};
        output.velocity = {position.vx, position.vy, position.vz};
        output.ref_lat = _ref_lat;
        output.ref_lon = _ref_lon;
        output.ref_alt = _ref_alt;
        _local_position_publisher->publish(output);
    }

    void globalPosition(const GlobalPositionInt& position, int64_t received)
    {
        ifc_msgs::msg::AutopilotGlobalPosition output;
        output.header.stamp = stamp(position.time_boot_ms, received);
        output.latitude = position.lat * 1e-7;
        output.longitude = position.lon * 1e-7;
        output.altitude = static_cast<float>(position.alt) * 1e-3f;
        _global_position_publisher->publish(output);
    }

    void origin(const GpsGlobalOrigin& origin)
    {
        _ref_lat = origin.latitude * 1e-7;
        _ref_lon = origin.longitude * 1e-7;
        _ref_alt = static_cast<float>(origin.altitude) * 1e-3f;
        _has_origin = true;
    }
};

}
