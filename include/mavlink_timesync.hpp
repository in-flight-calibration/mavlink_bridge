#pragma once

#include <mavlink_connection.hpp>
#include <time_sync.hpp>

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace mavlink_bridge
{

class MavlinkTimesync : public rclcpp::Node
{
    using Timesync = mavlink::common::msg::TIMESYNC;

public:
    using ClockOffsetCallback = std::function<void(const ClockOffset& clock_offset)>;

    explicit MavlinkTimesync(std::shared_ptr<MavlinkConnection> connection)
        : rclcpp::Node("mavlink_timesync"),
          _connection(std::move(connection)),
          _time_sync(declareTimeSyncParameters())
    {
        const int64_t period_ms = declare_parameter<int64_t>("mavlink_bridge.timesync.period_ms", 100);

        _connection->subscribe([this](const mavlink::mavlink_message_t& message, int64_t received) { receive(message, received); });
        _timer = create_wall_timer(std::chrono::milliseconds(period_ms), [this] { request(); });
    }

    void subscribe(const ClockOffsetCallback& callback)
    {
        _callbacks.push_back(callback);
    }

private:
    std::shared_ptr<MavlinkConnection> _connection;
    TimeSync _time_sync;
    std::vector<ClockOffsetCallback> _callbacks;
    rclcpp::TimerBase::SharedPtr _timer;

    TimeSyncParameters declareTimeSyncParameters()
    {
        constexpr int64_t ms = 1'000'000;

        return {
            declare_parameter<int64_t>("mavlink_bridge.timesync.window_ms", 10'000) * ms,
            declare_parameter<int64_t>("mavlink_bridge.timesync.slice_ms", 1'000) * ms,
            static_cast<std::size_t>(declare_parameter<int64_t>("mavlink_bridge.timesync.min_samples", 5)),
            declare_parameter<int64_t>("mavlink_bridge.timesync.max_rtt_ms", 100) * ms,
        };
    }

    void request()
    {
        Timesync request{};
        request.tc1 = 0;
        request.ts1 = now().nanoseconds();
        request.target_system = _connection->systemId();
        request.target_component = _connection->componentId();
        _connection->send(request);
    }

    void receive(const mavlink::mavlink_message_t& message, int64_t received)
    {
        if (message.msgid != Timesync::MSG_ID)
        {
            return;
        }

        const auto response = MavlinkConnection::decode<Timesync>(message);
        const bool addressed = response.target_system == 0
            || (response.target_system == _connection->systemId() && response.target_component == MavlinkConnection::own_component_id);

        if (response.tc1 == 0 || !addressed)
        {
            return;
        }

        _time_sync.add(response.ts1, response.tc1, received);

        if (!_time_sync.clockOffset())
        {
            return;
        }

        for (const ClockOffsetCallback& callback : _callbacks)
        {
            callback(*_time_sync.clockOffset());
        }
    }
};

}
