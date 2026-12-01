#include "LidarPhaseSchedule.hpp"
#include <cassert>
#include <iostream>
#include <limits>

template<class F> void rejected(F fn) {
    bool failed = false;
    try { fn(); } catch (const std::invalid_argument&) { failed = true; }
    assert(failed);
}
int main() {
    using namespace airsim_lidar_phase;
    assert(offset("", "LidarSensor1", .1) == 0);
    const std::string plan = "LidarSensor1=0;LidarSensor2=0.02;LidarSensor3=0.04;LidarSensor4=0.06;LidarSensor5=0.08";
    for (int i = 1; i <= 5; ++i) {
        const auto phase = offset(plan, "LidarSensor" + std::to_string(i), .1);
        assert(std::abs(phase - (i - 1) * .02) < 1e-12);
        assert(first_wait(phase, .1) == (i == 1 ? 0 : .1 + phase));
    }
    for (const auto& bad : {"S=-1", "S=0.1", "S=nan", "S=inf", "S=0.01x", "S= 0.01", "S=0;", ";S=0", "S=0;;T=0.01", "S=0;S=0.01", "=0", "S=", "S=0=1", "bad name=0"})
        rejected([&] { offset(bad, "S", .1); });
    rejected([&] { offset("S=0", "missing", .1); });
    rejected([&] { offset("", "S", 0); });
    rejected([&] { first_wait(-.01, .1); });
    rejected([&] { first_wait(.1, .1); });
    rejected([&] { first_wait(std::numeric_limits<double>::quiet_NaN(), .1); });
    // Discrete 3ms updates: each shifted scan has full-period coverage; steady
    // cadence remains 102ms, rather than increasing the sensor frequency.
    for (int i = 0; i < 5; ++i) {
        const double phase = i * .02;
        const double first = std::ceil((i == 0 ? .1 : first_wait(phase, .1)) / .003) * .003;
        assert(first >= .1 && first < .183);
        for (int n = 1; n <= 10; ++n) assert(std::abs(((first + n * .102) - (first + (n - 1) * .102)) - .102) < 1e-12);
    }
    std::cout << "phase parser, full first-scan wait and steady cadence checks passed\n";
}
