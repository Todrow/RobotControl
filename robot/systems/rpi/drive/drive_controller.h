#pragma once

#include <string>

#include "drive_config.h"
#include "protocol.h"

struct WheelPower {
    int right = 0;
    int left = 0;
};

// Share of the commanded speed left on the inner wheel of a diagonal; the outer
// wheel keeps the full speed. Lower means a tighter arc.
constexpr float kDiagonalInnerFactor = 0.5f;

// Signed power: positive moves forward, negative moves backward.
// LEFT/RIGHT turn in place. Diagonals drive both wheels the same way and slow
// down the wheel on the side of the turn, so the robot follows an arc; while
// reversing this steers like a car in reverse -- S+D takes the tail to the
// right, which rotates the hull the opposite way to a plain RIGHT command.
// Malformed commands produce a stopped setpoint.
WheelPower driveWheelPower(const proto::DriveCommand& command) noexcept;
std::string formatWheelCommand(const WheelPower& power);

// Initialize, apply, stop and takeYawHeadingDeg from the command thread only.
class DriveController {
public:
    explicit DriveController(const DriveOptions& options);
    ~DriveController();

    DriveController(const DriveController&) = delete;
    DriveController& operator=(const DriveController&) = delete;

    bool initialize();
    bool apply(const proto::DriveCommand& command);
    bool stop() noexcept;

    // Non-blocking: drains whatever the ESP32 has sent on the same UART since
    // the last call, and hands back the most recent gyro heading it found (the
    // "G:" field of the telemetry line, see uart_protocol.h) in degrees. The
    // value is accumulated since the ESP32 booted -- not wrapped, not zeroed to
    // any particular frame -- so a caller wanting a rotation has to difference
    // two readings itself, which is exactly what SLAM does with it.
    // Returns false when nothing new arrived since the previous call (disabled
    // UART, ESP32 has no IMU, or simply no fresh line yet); `yaw_heading_deg` is
    // left untouched in that case.
    bool takeYawHeadingDeg(float& yaw_heading_deg) noexcept;
    bool takeLightSample(int& raw, int& millivolts) noexcept;

private:
    void closeDevice() noexcept;
#if defined(__linux__)
    void pollUart() noexcept;
#endif

    const DriveOptions options_;
    int fd_ = -1;
    bool initialized_ = false;
    bool incomplete_frame_ = false;

    // Telemetry line reassembly, mirrors the ESP32 side's own receive loop.
    char rx_line_[40] = {};
    size_t rx_length_ = 0;
    bool rx_discard_ = false;
    bool yaw_heading_fresh_ = false;
    float yaw_heading_deg_ = 0.0f;
    bool light_fresh_ = false;
    int light_raw_ = 0, light_mv_ = 0;
};
