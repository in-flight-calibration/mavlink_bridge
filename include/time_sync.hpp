#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

namespace mavlink_bridge
{

struct ClockOffset
{
    int64_t time;
    int64_t offset;
    double drift;

    int64_t at(int64_t local_time) const
    {
        return offset + std::llround(drift * static_cast<double>(local_time - time));
    }
};

struct TimeSyncParameters
{
    int64_t window;
    int64_t slice;
    std::size_t min_samples;
    int64_t max_rtt;
};

class TimeSync
{
public:
    explicit TimeSync(const TimeSyncParameters& parameters) : _parameters(parameters)
    {
    }

    void add(int64_t ts1, int64_t tc1, int64_t t2)
    {
        const int64_t rtt = t2 - ts1;

        if (rtt < 0 || rtt > _parameters.max_rtt)
        {
            return;
        }

        const int64_t time = ts1 + rtt / 2;
        const Sample sample{time, rtt, time - tc1};

        if (!_samples.empty() && _samples.back().time / _parameters.slice == time / _parameters.slice)
        {
            if (rtt < _samples.back().rtt)
            {
                _samples.back() = sample;
            }
        }
        else
        {
            _samples.push_back(sample);
        }

        while (_samples.front().time < time - _parameters.window)
        {
            _samples.pop_front();
        }

        _clock_offset = fit();
    }

    const std::optional<ClockOffset>& clockOffset() const
    {
        return _clock_offset;
    }

private:
    struct Sample
    {
        int64_t time;
        int64_t rtt;
        int64_t offset;
    };

    TimeSyncParameters _parameters;
    std::deque<Sample> _samples;
    std::optional<ClockOffset> _clock_offset;

    std::optional<ClockOffset> fit() const
    {
        if (_samples.size() <= _parameters.min_samples)
        {
            return std::nullopt;
        }

        const auto completed = _samples.end() - 1;
        const Sample& first = _samples.front();
        const double count = static_cast<double>(_samples.size() - 1);
        double mean_time = 0.0;
        double mean_offset = 0.0;

        for (auto sample = _samples.begin(); sample != completed; ++sample)
        {
            mean_time += static_cast<double>(sample->time - first.time) / count;
            mean_offset += static_cast<double>(sample->offset - first.offset) / count;
        }

        double covariance = 0.0;
        double variance = 0.0;

        for (auto sample = _samples.begin(); sample != completed; ++sample)
        {
            const double time = static_cast<double>(sample->time - first.time) - mean_time;
            covariance += time * (static_cast<double>(sample->offset - first.offset) - mean_offset);
            variance += time * time;
        }

        return ClockOffset{
            first.time + std::llround(mean_time),
            first.offset + std::llround(mean_offset),
            variance > 0.0 ? covariance / variance : 0.0};
    }
};

}
