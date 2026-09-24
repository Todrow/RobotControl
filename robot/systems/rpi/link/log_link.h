#pragma once
// The log channel to the operator: answers "give me the last N records" from
// the black-box log directory (see common/log_protocol.h).
//
// Read-only and independent of the logger itself: it reads the segment files
// the logger has already written, keeps the records whose CRC checks out and
// drops a half-written last line, exactly like read_blackbox.py.
// Failing to listen does not stop the robot -- logs are not worth a robot.

#include <filesystem>

#include "state.h"

void runLogLink(const std::filesystem::path& log_directory, RobotState& state);
