#pragma once

#include "control/safety/footprint.h"
#include "tuning.h"
#include "systems/rpi/lidar/scan.h"

// Angles are in radians, relative to the scan heading, positive to the left.
// Check the rectangle through the requested angle and any motion while braking.
inline bool pivotBlocked(const LaserScan& scan, const RobotFootprint& hull,
                         float from_rad, float to_rad, float margin_mm) {
    constexpr float max_step_rad = tuning::safety::pivot_step_rad;
    const int steps = std::max(1, static_cast<int>(
        std::ceil(std::abs(to_rad - from_rad) / max_step_rad)));
    const float step = (to_rad - from_rad) / steps;
    // Cover corner movement between sampled angles as well as at the samples.
    const float clearance_mm = margin_mm + 500.0f * hull.radiusM() * std::abs(step);
    for (int i = 0; i <= steps; ++i) {
        const float angle = from_rad + i * step;
        const float c = std::cos(angle), s = std::sin(angle);
        for (const auto& beam : scan.points) {
            if (hull.clearanceMm(c * beam.x + s * beam.y, -s * beam.x + c * beam.y) <= clearance_mm)
                return true;
        }
    }
    return false;
}
