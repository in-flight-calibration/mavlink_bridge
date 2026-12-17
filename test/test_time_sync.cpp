#include <time_sync.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>

namespace
{

constexpr int64_t ms = 1'000'000;
constexpr int64_t start = 1'700'000'000'000'000'000;
constexpr int64_t period = 100 * ms;

bool check(bool condition, const char* message)
{
    if (!condition)
    {
        std::fprintf(stderr, "FAILED: %s\n", message);
    }

    return condition;
}

struct Clock
{
    int64_t offset;
    double drift;

    int64_t at(int64_t time) const
    {
        return offset + std::llround(drift * static_cast<double>(time - start));
    }
};

int64_t exchange(mavlink_bridge::TimeSync& sync, const Clock& clock, int64_t ts1, int64_t forward, int64_t back)
{
    const int64_t arrival = ts1 + forward;
    sync.add(ts1, arrival - clock.at(arrival), arrival + back);
    return arrival + back;
}

mavlink_bridge::TimeSync create()
{
    return mavlink_bridge::TimeSync({10'000 * ms, 1'000 * ms, 5, 100 * ms});
}

double maxError(const Clock& clock, int64_t spike, int spike_every)
{
    std::mt19937 rng(1);
    std::uniform_int_distribution<int64_t> delay(ms / 2, 3 * ms);
    mavlink_bridge::TimeSync sync = create();
    double max_error = 0.0;

    for (int i = 0; i < 600; ++i)
    {
        const int64_t back = delay(rng) + (i % spike_every == 0 ? spike : 0);
        const int64_t received = exchange(sync, clock, start + i * period, delay(rng), back);

        if (i >= 100 && sync.clockOffset())
        {
            max_error = std::max(max_error, std::abs(static_cast<double>(sync.clockOffset()->at(received) - clock.at(received))));
        }
    }

    return max_error / ms;
}

}

int main()
{
    const Clock constant{start, 0.0};
    const Clock sitl{start, 0.012};
    bool ok = true;

    mavlink_bridge::TimeSync sync = create();

    for (int i = 0; i < 30; ++i)
    {
        exchange(sync, constant, start + i * period, ms, ms);
    }

    ok &= check(!sync.clockOffset(), "no offset before 5 slices");

    exchange(sync, constant, start + 3'000 * ms, -2 * ms, ms);
    exchange(sync, constant, start + 4'000 * ms, 100 * ms, 100 * ms);
    ok &= check(!sync.clockOffset(), "negative and too long round trips rejected");

    for (int i = 30; i < 60; ++i)
    {
        exchange(sync, constant, start + i * period, ms, ms);
    }

    ok &= check(sync.clockOffset() && sync.clockOffset()->at(start + 6'000 * ms) == start, "exact offset with symmetric delays");

    const double constant_error = maxError(constant, 0, 1);
    const double drift_error = maxError(sitl, 0, 1);
    const double spike_error = maxError(sitl, 40 * ms, 3);
    std::printf("max error: constant %.3f ms, drift %.3f ms, drift with load spikes %.3f ms\n", constant_error, drift_error, spike_error);

    ok &= check(constant_error < 1.0, "constant offset within 1 ms with asymmetric delays");
    ok &= check(drift_error < 1.0, "12 ms/s drift followed within 1 ms");
    ok &= check(spike_error < 1.0, "every third reply delayed 40 ms ignored within 1 ms");

    std::printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
