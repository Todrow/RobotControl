#pragma once

#include "control/safety/footprint.h"
#include "systems/rpi/lidar/scan.h"

#include <algorithm>
#include <cmath>
#include <limits>

// Travel available before the moving front (or rear) edge and its rounded
// clearance margin reach a lidar return. Side walls outside the swept strip
// do not spend longitudinal braking distance.
inline float straightTravelMm(const LaserScan& scan, bool reverse,
                              const RobotFootprint& hull, float clearance_mm) {
    const float clearance = clearance_mm / 1000.0f;
    const float nose = reverse ? hull.back_m : hull.front_m;
    float nearest = std::numeric_limits<float>::infinity();
    for (const auto& beam : scan.points) {
        if (!std::isfinite(beam.x) || !std::isfinite(beam.y)) continue;
        const float forward = reverse ? -beam.x : beam.x;
        if (forward < 0) continue;
        const float ahead = forward - nose;
        const float lateral = std::abs(beam.y);
        if (ahead < 0 && lateral > hull.half_width_m) continue;
        const float side = std::max(0.0f, lateral - hull.half_width_m);
        if (side >= clearance) continue;
        const float corner = std::sqrt(clearance * clearance - side * side);
        nearest = std::min(nearest, (ahead - corner) * 1000.0f);
    }
    return nearest;
}
