#pragma once
#include <algorithm>
#include <cmath>

#include "tuning.h"

// Measured from the lidar centre by the operator; metres, x forward, y left.
struct RobotFootprint {
    float front_m = tuning::footprint::front_m;
    float back_m = tuning::footprint::back_m;
    float half_width_m = tuning::footprint::half_width_m;

    float radiusM() const noexcept {
        return std::hypot(std::max(front_m, back_m), half_width_m);
    }
    float clearanceMm(float x, float y) const noexcept {
        const float dx = std::max({x - front_m, -back_m - x, 0.0f});
        const float dy = std::max(std::fabs(y) - half_width_m, 0.0f);
        return std::hypot(dx, dy) * 1000.0f;
    }
};
