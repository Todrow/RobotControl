#pragma once

#include <charconv>
#include <string_view>

// A hardware adapter emits an integer millimetre distance for a valid echo.
// No echo or a sensor fault does not publish a distance.
inline bool parseSonarTelemetry(std::string_view line, int& distance_mm) {
    constexpr std::string_view prefix = "SONAR:";
    if (line.substr(0, prefix.size()) != prefix) return false;
    line.remove_prefix(prefix.size());
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    if (line.empty()) return false;
    int mm = 0;
    const auto* end = line.data() + line.size();
    const auto parsed = std::from_chars(line.data(), end, mm);
    if (parsed.ec != std::errc{} || parsed.ptr != end || mm < 1 || mm > 6000) return false;
    distance_mm = mm;
    return true;
}
