#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "tuning.h"

struct ServoAxisConfig {
    int channel = tuning::servo::pitch_channel;
    int min_us = tuning::servo::min_us;
    int center_us = tuning::servo::center_us;
    int max_us = tuning::servo::max_us;
    bool inverted = tuning::servo::inverted;
};

struct ServoOptions {
    bool enabled = tuning::servo::enabled;
    // Empty means the Pi 4 PWM0 device (DT node pwm@7e20c000), not any PWM chip.
    std::string pwm_chip = tuning::servo::pwm_chip;
    ServoAxisConfig pitch;
    ServoAxisConfig yaw{tuning::servo::yaw_channel};
};

inline bool validServoAxis(const ServoAxisConfig& axis) {
    return axis.channel >= 0 && axis.channel <= 1 &&
           axis.min_us >= 500 && axis.max_us <= 2500 &&
           axis.min_us < axis.center_us && axis.center_us < axis.max_us;
}

// CameraState contains absolute normalized positions, not angular velocities.
// Return false for malformed values; never turn NaN into a hardware setpoint.
inline bool servoPulseWidth(float value, const ServoAxisConfig& axis, int& pulse_us) {
    if (!std::isfinite(value) || !validServoAxis(axis)) return false;
    const double normalized = std::clamp(static_cast<double>(value), -1.0, 1.0) *
                              (axis.inverted ? -1.0 : 1.0);
    const int span = normalized < 0.0 ? axis.center_us - axis.min_us
                                      : axis.max_us - axis.center_us;
    pulse_us = std::clamp(static_cast<int>(std::lround(axis.center_us + normalized * span)),
                          axis.min_us, axis.max_us);
    return true;
}
