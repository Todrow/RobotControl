#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "systems/rpi/lidar/lidar_distances.h"
#include "tuning.h"
#include "systems/rpi/lidar/scan.h"
#include "control/safety/footprint.h"

// SDK-independent conversion, shared by real acquisition and offline tests.
// A missing return is not evidence of free space. Require angular coverage in
// each 60 degree sector; distant VALID returns still prove the near field clear.
namespace lidar_processing {
constexpr float kPi = 3.14159265358979f;
inline float robotAngle(float raw, float offset, bool mirror) {
    float a = std::fmod((raw - offset) * (mirror ? -1.0f : 1.0f), 360.0f);
    return a < 0.0f ? a + 360.0f : a;
}

struct Result {
    LaserScan scan;
    LidarDistances distances;
    LidarDistances turn_distances;
};

// Hardware SDK points carry a timestamp. Simulated points are simultaneous.
template <class Point, class = void>
struct PointTimestamp {
    static std::chrono::steady_clock::time_point read(const Point&) { return {}; }
};

template <class Point>
struct PointTimestamp<Point, std::void_t<decltype(std::declval<Point>().stamp)>> {
    static std::chrono::steady_clock::time_point read(const Point& point) {
        return std::chrono::steady_clock::time_point(std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(std::chrono::nanoseconds(point.stamp)));
    }
};

template <class Points>
Result convert(const Points& points, float clamp_mm, float offset, bool mirror,
               const RobotFootprint& footprint = {}) {
    Result out;
    std::array<float, proto::SECTOR_COUNT> nearest;
    std::array<float, proto::SECTOR_COUNT> turning;
    turning.fill(clamp_mm);
    std::array<unsigned, proto::SECTOR_COUNT> coverage{};
    nearest.fill(clamp_mm);
    out.scan.points.reserve(points.size());
    for (const auto& p : points) {
        if (!std::isfinite(p.angle) || p.distance < tuning::lidar::scan_min_range_mm ||
            p.distance > tuning::lidar::scan_max_range_mm ||
            p.intensity == 0) continue;
        const float angle = robotAngle(p.angle, offset, mirror);
        const float shifted = std::fmod(angle + 30.0f, 360.0f);
        const int sector = static_cast<int>(shifted / 60.0f);
        const int bin = static_cast<int>(shifted / 10.0f) % 6;
        coverage[sector] |= 1u << bin;
        const float r = static_cast<float>(p.distance) / 1000.0f;
        const float a = angle * kPi / 180.0f;
        const float x = r * std::cos(a), y = -r * std::sin(a);
        nearest[sector] = std::min(nearest[sector], std::max(0.01f, footprint.clearanceMm(x, y)));
        turning[sector] = std::min(turning[sector],
            std::max(0.01f, static_cast<float>(p.distance) - footprint.radiusM() * 1000.0f));
        out.scan.points.push_back({x, y, PointTimestamp<std::decay_t<decltype(p)>>::read(p)});
    }
    std::array<float, proto::SECTOR_COUNT> values;
    for (int s = 0; s < proto::SECTOR_COUNT; ++s) {
        unsigned bits = coverage[s];
        int bins = 0;
        while (bits) { bins += static_cast<int>(bits & 1u); bits >>= 1u; }
        values[s] = bins >= tuning::lidar::min_covered_bins ? nearest[s] : proto::UNKNOWN_TELEMETRY_VALUE;
    }
    out.distances = {values[0], values[1], values[2], values[3], values[4], values[5]};
    for (int s = 0; s < proto::SECTOR_COUNT; ++s)
        if (std::isfinite(values[s])) values[s] = turning[s];
    out.turn_distances = {values[0], values[1], values[2], values[3], values[4], values[5]};
    return out;
}
}  // namespace lidar_processing
