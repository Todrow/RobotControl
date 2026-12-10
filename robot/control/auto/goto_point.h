#pragma once
// Drive to one place the operator tapped on the map.
//
// The simple half of autonomy: the goal is given, so there is no frontier to
// weigh up and nothing to decide. What is left is planning a route there, and
// admitting when there is not one.
//
// A* rather than the explorer sweep, because there is exactly one destination.
// The sweep walks the whole reachable map to price every candidate at once,
// which is the right trade when there are dozens of candidates and the wrong one
// when there is a single known point a few metres away.
//
// The point is almost always in space the robot has not mapped -- that is the
// reason to tap it -- so this depends entirely on the planner treating unknown
// cells as drivable at a surcharge. Safety does not: the command still goes
// through the drive gate, which stops the robot at whatever the lidar finds when
// the guess turns out to be a wall.

#include <chrono>
#include <vector>

#include "control/auto/map_types.h"
#include "tuning.h"
#include "control/auto/path_follower.h"
#include "control/auto/planner.h"
#include "options.h"
#include "protocol.h"
#include "state.h"

class GotoPoint {
public:
    GotoPoint(const AutonomyOptions& options, float min_match_score)
        : options_(options), min_match_score_(min_match_score) {}

    // A tap lands somewhere unknown, or inside a wall the operator misjudged by
    // a few centimetres. Rather than refuse, the goal slides to the nearest cell
    // the robot could stand in -- up to this far away, after which the operator
    // plainly meant somewhere the robot cannot go.
    static constexpr int kGoalSearchCells = tuning::planner::goal_search_cells;

    // The operator picked a new destination. Replaces whatever was being driven
    // to; there is no queue, because a second tap means "not there, here".
    void setTarget(const WorldPoint& target);

    proto::DriveCommand step(const MapSnapshot& snapshot, const Pose2D& steering_pose);

    // Done with this target, for either reason. The caller drops back to manual
    // on either of these -- sitting in an autonomous mode with nothing to do
    // would leave the operator looking at a button that claims the robot is
    // driving itself.
    bool arrived() const noexcept { return arrived_; }
    bool unreachable() const noexcept { return unreachable_; }

    // False until the operator has actually named somewhere to go. Without this
    // a freshly reset driver would read as "drive to (0, 0)", which is a real
    // place -- wherever SLAM started -- and it would set off for it.
    bool haveTarget() const noexcept { return have_target_; }

    const std::vector<WorldPoint>& path() const noexcept { return follower_.path(); }
    bool haveGoal() const noexcept { return have_goal_; }
    WorldPoint goal() const noexcept { return goal_; }

    void reset();

private:
    bool planPath(const MapSnapshot& snapshot);

    const AutonomyOptions options_;
    const float min_match_score_;

    planner::CostGrid cost_;
    PathFollower follower_;

    // Where the operator tapped, kept apart from `goal_`: the goal is where the
    // robot will actually stand, which may have slid off a wall, and re-planning
    // from a drifting pose has to start from what was asked for rather than from
    // the last compromise.
    WorldPoint target_;
    WorldPoint goal_;
    bool have_target_ = false;
    bool have_goal_ = false;
    bool arrived_ = false;
    bool unreachable_ = false;

    std::chrono::steady_clock::time_point planned_at_{};
    std::chrono::steady_clock::time_point started_at_{};
};
