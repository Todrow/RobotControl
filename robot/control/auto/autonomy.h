#pragma once
// The autonomy thread: reads the map, publishes drive commands into RobotState.
//
// One thread for both autonomous modes rather than one each. They are mutually
// exclusive by construction -- the robot is exploring, or driving to a point, or
// neither -- so two threads would spend their lives checking whether it is the
// other one turn, and both would be writing the same command slot.
//
// It publishes a command and a plan, and nothing else. The drive belongs to the
// control loop, which runs whatever arrives here through the same safety gate as
// an operator command. Autonomy cannot bypass the gate, because autonomy does
// not know the gate exists.

#include "options.h"
#include "state.h"

void runAutonomy(const RobotOptions& options, RobotState& state);
