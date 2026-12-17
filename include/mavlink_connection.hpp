#pragma once

#include <mavconn/interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace mavlink_bridge
{

class MavlinkConnection : public rclcpp::Node
{
    using Heartbeat = mavlink::minimal::msg::HEARTBEAT;

public:
    using MessageCallback = std::function<void(const mavlink::mavlink_message_t& message, int64_t received)>;

    static constexpr uint8_t own_component_id = static_cast<uint8_t>(mavlink::minimal::MAV_COMPONENT::COMP_ID_ONBOARD_COMPUTER);

    MavlinkConnection()
        : rclcpp::Node("mavlink_connection"),
          _endpoint(declare_parameter<std::string>("mavlink_bridge.autopilot.endpoint", "udp://0.0.0.0:14620@")),
          _system_id(static_cast<uint8_t>(declare_parameter<int>("mavlink_bridge.autopilot.system_id", 1))),
          _component_id(static_cast<uint8_t>(declare_parameter<int>("mavlink_bridge.autopilot.component_id", 1)))
    {
    }

    ~MavlinkConnection() override
    {
        close();
    }

    template <typename Message>
    static Message decode(const mavlink::mavlink_message_t& message)
    {
        Message decoded{};
        mavlink::MsgMap map(&message);
        decoded.deserialize(map);
        return decoded;
    }

    uint8_t systemId() const
    {
        return _system_id;
    }

    uint8_t componentId() const
    {
        return _component_id;
    }

    void subscribe(const MessageCallback& callback)
    {
        _message_callbacks.push_back(callback);
    }

    void connect()
    {
        try
        {
            _link = mavconn::MAVConnInterface::open_url(_endpoint, _system_id, own_component_id,
                [this](const mavlink::mavlink_message_t* message, mavconn::Framing framing) { receive(*message, framing); },
                [this] { closed(); });
        }
        catch (const std::exception& error)
        {
            RCLCPP_FATAL(get_logger(), "%s", error.what());
            throw;
        }

        RCLCPP_INFO(get_logger(), "Link opened %s (autopilot %u/%u)", _endpoint.c_str(), _system_id, _component_id);
    }

    void close()
    {
        if (_link)
        {
            _link->port_closed_cb = nullptr;
            _link->close();
            _link.reset();
        }
    }

    void send(const mavlink::Message& message)
    {
        _link->send_message_ignore_drop(message, own_component_id);
    }

private:
    static constexpr int64_t heartbeat_timeout = 3'000'000'000;

    std::string _endpoint;
    uint8_t _system_id;
    uint8_t _component_id;

    std::vector<MessageCallback> _message_callbacks;
    int64_t _last_heartbeat = std::numeric_limits<int64_t>::min();

    mavconn::MAVConnInterface::Ptr _link;

    void closed()
    {
        RCLCPP_FATAL(get_logger(), "Link %s closed", _endpoint.c_str());
        rclcpp::shutdown();
    }

    void receive(const mavlink::mavlink_message_t& message, mavconn::Framing framing)
    {
        const int64_t received = now().nanoseconds();

        if (framing != mavconn::Framing::ok || message.sysid != _system_id || message.compid != _component_id)
        {
            return;
        }

        if (message.msgid == Heartbeat::MSG_ID)
        {
            heartbeat(received);
        }

        for (const MessageCallback& callback : _message_callbacks)
        {
            callback(message, received);
        }
    }

    void heartbeat(int64_t received)
    {
        const bool connected = _last_heartbeat != std::numeric_limits<int64_t>::min() && received - _last_heartbeat <= heartbeat_timeout;
        _last_heartbeat = received;

        if (connected)
        {
            return;
        }

        RCLCPP_INFO(get_logger(), "Autopilot %u/%u connected", _system_id, _component_id);
    }
};

}
