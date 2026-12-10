#pragma once

#include "systems/rpi/imu/orientation.h"
#include "systems/rpi/lidar/scan.h"

inline void rotateBeam(ScanPoint& point, double radians) {
    const auto c = static_cast<float>(std::cos(radians));
    const auto s = static_cast<float>(std::sin(radians));
    const float x = point.x * c - point.y * s;
    point.y = point.x * s + point.y * c;
    point.x = x;
}

// Keep every raw hit. A hit rotated into the latest measured chassis frame
// can only shorten the distance available for forward or reverse travel.
inline void appendRotatedSafetyHits(LaserScan& scan, const std::vector<imu::Heading>& history) {
    if (history.empty()) return;
    const auto& latest = history.back();
    const auto count = scan.points.size();
    scan.points.reserve(count * 2);
    for (size_t i = 0; i < count; ++i) {
        auto point = scan.points[i];
        const auto heading = imu::headingAt(history, point.stamp);
        if (!heading || heading->segment != latest.segment ||
            std::abs(heading->radians - latest.radians) < 0.001) continue;
        rotateBeam(point, heading->radians - latest.radians);
        scan.points.push_back(point);
    }
}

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
    for (size_t i = 0; i < scan.points.size(); ++i)
        rotateBeam(scan.points[i], rotations[i]);
    return true;
}
