#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

namespace imu {

struct MagneticField {
    // Calibrated vector in chassis coordinates: forward, left, up, in nT.
    int32_t x = 0, y = 0, z = 0;
};

struct Sample {
    uint32_t millis = 0; // ESP32 uptime at acquisition, unsigned wrap allowed
    int32_t gyro_mdps = 0; // positive counter-clockwise about the chassis Z axis
    bool has_magnetic_field = false;
    MagneticField magnetic;
};

// May also be called by another MCU/bridge that uses the same UART contract.
inline size_t formatLine(char* buffer, size_t capacity, const Sample& sample) noexcept {
    const auto time = static_cast<unsigned long>(sample.millis);
    const auto gyro = static_cast<long>(sample.gyro_mdps);
    const int count = sample.has_magnetic_field ?
        snprintf(buffer, capacity, "IMU:%lu,%ld,%ld,%ld,%ld\n", time, gyro,
            static_cast<long>(sample.magnetic.x), static_cast<long>(sample.magnetic.y),
            static_cast<long>(sample.magnetic.z)) :
        snprintf(buffer, capacity, "IMU:%lu,%ld\n", time, gyro);
    return count > 0 && static_cast<size_t>(count) < capacity ? static_cast<size_t>(count) : 0;
}

} // namespace imu
