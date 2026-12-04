// Optional scan scheduling only. No timestamps, ray budgets or safety limits change.
#pragma once
#include <cmath>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>

namespace airsim_lidar_phase {
inline double offset(const std::string& plan, const std::string& sensor, double period)
{
    if (!std::isfinite(period) || period <= 0) throw std::invalid_argument("invalid LiDAR period");
    if (plan.empty()) return 0; // Original engine behavior, opt-in only.
    std::map<std::string, double> values;
    std::size_t start = 0;
    while (start < plan.size()) {
        const auto end = plan.find(';', start);
        const auto item = plan.substr(start, end == std::string::npos ? end : end - start);
        const auto eq = item.find('=');
        if (eq == std::string::npos || eq == 0 || eq + 1 == item.size()
            || item.find('=', eq + 1) != std::string::npos)
            throw std::invalid_argument("invalid LiDAR phase entry");
        const auto key = item.substr(0, eq);
        if (key.find_first_of(" \t\r\n") != std::string::npos)
            throw std::invalid_argument("invalid LiDAR sensor name");
        std::istringstream input(item.substr(eq + 1));
        input.imbue(std::locale::classic());
        input >> std::noskipws;
        double phase;
        if (!(input >> phase) || input.peek() != std::char_traits<char>::eof()
            || !std::isfinite(phase) || phase < 0 || phase >= period)
            throw std::invalid_argument("LiDAR phase outside original scan period");
        if (!values.emplace(key, phase).second)
            throw std::invalid_argument("duplicate LiDAR phase sensor");
        if (end == std::string::npos) break;
        start = end + 1;
        if (start == plan.size()) throw std::invalid_argument("empty LiDAR phase entry");
    }
    const auto found = values.find(sensor);
    if (found == values.end()) throw std::invalid_argument("LiDAR sensor missing from phase plan");
    return found->second;
}
inline double first_wait(double phase, double period)
{
    if (!std::isfinite(phase) || !std::isfinite(period) || period <= 0 || phase < 0 || phase >= period)
        throw std::invalid_argument("invalid LiDAR phase/period");
    // A shifted first scan must still span at least one full original period.
    // Starting after phase alone would produce a short, partially observed scan.
    return phase == 0 ? 0 : period + phase;
}
}
