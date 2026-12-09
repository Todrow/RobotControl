#pragma once

#include <optional>
#include <string>
#include <vector>

#include "drive_config.h"
#include "tuning.h"
#include "protocol.h"
#include "systems/esp32/imu_telemetry.h"

struct WheelPower {
    int right = 0;
    int left = 0;
};

// Share of the commanded speed left on the inner wheel of a diagonal; the outer
// wheel keeps the full speed. Lower means a tighter arc.
constexpr float kDiagonalInnerFactor = tuning::drive::diagonal_inner_factor;

// Signed power: positive moves forward, negative moves backward.
// LEFT/RIGHT turn in place. Diagonals drive both wheels the same way and slow
// down the wheel on the side of the turn, so the robot follows an arc; while
// reversing this steers like a car in reverse -- S+D takes the tail to the
// right, which rotates the hull the opposite way to a plain RIGHT command.
// Malformed commands produce a stopped setpoint.
WheelPower driveWheelPower(const proto::DriveCommand& command) noexcept;
std::string formatWheelCommand(const WheelPower& power);

// Initialize, apply, stop and readTelemetry from the command thread only.
class DriveController {
public:
    explicit DriveController(const DriveOptions& options);
    ~DriveController();

    DriveController(const DriveController&) = delete;
    DriveController& operator=(const DriveController&) = delete;

    bool initialize();
    bool apply(const proto::DriveCommand& command);
    bool stop() noexcept;

    struct Telemetry {
        std::vector<imu::Sample> imu_samples;
        std::optional<int32_t> fused_heading_centideg;
        bool has_light = false;
        int light_raw = 0, light_mv = 0;
        int sonar_mm = -1;
    };
    Telemetry readTelemetry();

private:
    void closeDevice() noexcept;

    const DriveOptions options_;
    int fd_ = -1;
    bool initialized_ = false;
    bool incomplete_frame_ = false;

    // Telemetry line reassembly, mirrors the ESP32 side's own receive loop.
    char rx_line_[80] = {};
    size_t rx_length_ = 0;
    bool rx_discard_ = false;
};
