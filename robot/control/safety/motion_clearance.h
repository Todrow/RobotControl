#pragma once

#include "state.h"
#include "tuning.h"
#include "systems/rpi/lidar/lidar_config.h"

constexpr int kSonarStopMm = tuning::safety::sonar_stop_mm;

inline DriveClearance motionClearance(const RobotState& state, const LidarOptions& options,
                                      const proto::DriveCommand& command, float extra_mm = 0) {
    using Direction = proto::Direction;
    if (command.speed > 0 && (command.direction == Direction::FORWARD ||
        command.direction == Direction::FORWARD_LEFT || command.direction == Direction::FORWARD_RIGHT)) {
        const auto sonar = state.freshSonarMm();
        if (sonar && *sonar <= kSonarStopMm) return DriveClearance::Blocked;
    }
    if (!options.enforce) return DriveClearance::Clear;
    return state.obstacles.clearance(command, options.zone,
                                     std::chrono::milliseconds(options.max_age_ms), extra_mm);
}
