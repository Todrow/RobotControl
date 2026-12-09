#pragma once

#include "systems/rpi/imu/orientation.h"
#include "systems/rpi/lidar/scan.h"

// Express all rays in the chassis frame at the start of the revolution.
// Commit only if the entire scan is covered by one uninterrupted IMU segment.
// Rotation only: translation during the scan is unknown without odometry.
inline bool compensateScanRotation(LaserScan& scan, const std::vector<imu::Heading>& history,
                                   const imu::Heading& reference) {
    if (scan.points.empty()) return false;
    std::vector<double> rotations;
    rotations.reserve(scan.points.size());
    for (const auto& point : scan.points) {
        if (point.stamp == imu::Clock::time_point{} || point.stamp < reference.stamp)
            return false;
        const auto heading = imu::headingAt(history, point.stamp);
        if (!heading || heading->segment != reference.segment) return false;
        rotations.push_back(heading->radians - reference.radians);
    }
    for (size_t i = 0; i < scan.points.size(); ++i) {
        auto& point = scan.points[i];
        const auto c = static_cast<float>(std::cos(rotations[i]));
        const auto s = static_cast<float>(std::sin(rotations[i]));
        const float x = point.x * c - point.y * s;
        point.y = point.x * s + point.y * c;
        point.x = x;
    }
    return true;
}
