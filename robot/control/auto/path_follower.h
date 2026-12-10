#pragma once
// Turning a route into wheel commands, and deciding when the robot has arrived.
//
// Shared by both autonomous modes on purpose. Exploring and driving to a tapped
// point differ only in where the goal comes from; how the robot gets there, and
// what counts as getting there, must not be two separate answers that drift
// apart. The arrival rule in particular used to be an accident of the lookahead
// distance rather than anything stated -- see arrived() below.
//
// This produces a DriveCommand and nothing else. It never touches the drive: the
// command goes into RobotState and the control loop runs it through the same
// safety gate as an operator command. Autonomy cannot bypass the gate, because
// autonomy does not know the gate exists.

#include <cstddef>
#include <vector>

#include "control/auto/map_types.h"
#include "tuning.h"
#include "options.h"
#include "protocol.h"

namespace planner { class CostGrid; }

class PathFollower {
public:
    // How far ahead on the path to aim. Too short and the robot wobbles chasing
    // the point under its own nose; too long and it cuts corners into walls.
    static constexpr float kLookaheadM = tuning::planner::lookahead_m;

    // Adopt a freshly planned route. `goal` is the place actually wanted, which
    // is the last path cell but stated separately: a re-plan may stop short of
    // it, and arrival is judged against the goal, not against the route.
    void setPath(std::vector<WorldPoint> path, const WorldPoint& goal);

    void clear();

    bool empty() const noexcept { return path_.empty(); }
    const std::vector<WorldPoint>& path() const noexcept { return path_; }
    const WorldPoint& goal() const noexcept { return goal_; }

    // True once the robot got close enough to the goal to call it reached.
    //
    // "Close enough" is options.goal_tolerance_m -- roughly three grid cells --
    // and it is deliberately loose. With no odometry the pose comes entirely
    // from scan matching, so demanding the robot land on one particular 10 cm
    // cell would be demanding an accuracy the sensors do not have; it would
    // circle a goal it believes it keeps missing. Landing anywhere in the
    // neighbourhood is the honest test.
    bool arrived() const noexcept { return arrived_; }

    // One steering decision against the current pose.
    proto::DriveCommand step(const Pose2D& pose, const AutonomyOptions& options,
                             const planner::CostGrid& grid);

private:
    std::vector<WorldPoint> path_;
    WorldPoint goal_;
    size_t next_ = 0;
    bool arrived_ = false;
};
