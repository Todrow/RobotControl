#include "control/auto/goto_point.h"

#include <cstdio>
#include <utility>

namespace {

proto::DriveCommand stop() noexcept { return {proto::Direction::STOP, 0.0f}; }

}  // namespace

void GotoPoint::reset() {
    follower_.clear();
    have_target_ = false;
    have_goal_ = false;
    arrived_ = false;
    unreachable_ = false;
    planned_at_ = {};
    started_at_ = {};
}

void GotoPoint::setTarget(const WorldPoint& target) {
    reset();
    target_ = target;
    have_target_ = true;
    started_at_ = std::chrono::steady_clock::now();
    std::printf("[goto] target (%+.2f, %+.2f)\n", static_cast<double>(target.x),
                static_cast<double>(target.y));
}

bool GotoPoint::planPath(const MapSnapshot& snapshot) {
    int start_x = 0;
    int start_y = 0;
    int goal_x = 0;
    int goal_y = 0;
    if (!OccupancyGrid::toCell(snapshot.pose.x, snapshot.pose.y, start_x, start_y)) return false;
    // A tap outside the grid is not a place at all. The map the operator clicked
    // on is 40 m across; anything beyond it came from a misread transform.
    if (!OccupancyGrid::toCell(target_.x, target_.y, goal_x, goal_y)) return false;

    const int start = planner::CostGrid::node(start_x, start_y);
    const int wanted = planner::CostGrid::node(goal_x, goal_y);

    // Both ends may sit inside the inflated band: the robot whenever it hugs a
    // wall, the target whenever the operator tapped a doorway or was a few
    // centimetres out. Sliding each to the nearest cell that is actually
    // drivable is the difference between "cannot plan" and a route.
    const int goal = planner::nearestOpen(cost_, wanted, kGoalSearchCells, nullptr);
    if (goal < 0) return false;

    std::vector<int> route;
    if (!planner::findPath(cost_, start, goal, options_.unknown_extra, route)) return false;

    goal_ = planner::CostGrid::world(goal);
    have_goal_ = true;
    // The first cell of the route is the one the robot is standing in; steering
    // at it would mean aiming at itself.
    if (route.size() > 1) route.erase(route.begin());

    std::vector<WorldPoint> points;
    planner::toWorld(route, points);
    follower_.setPath(std::move(points), goal_);
    return true;
}

proto::DriveCommand GotoPoint::step(const MapSnapshot& snapshot, const Pose2D& steering_pose) {
    if (!have_target_ || arrived_ || unreachable_) return stop();

    if (snapshot.match_score < min_match_score_) {
        // SLAM does not trust its own pose, so neither do we. Stop and let it
        // re-acquire rather than drive on a position that may be wrong -- and do
        // not call the target unreachable over it, because nothing about the
        // target has been learnt.
        follower_.clear();
        return stop();
    }

    cost_.build(snapshot.grid, options_.clearanceM());

    const auto now = std::chrono::steady_clock::now();
    const bool stale =
        now - planned_at_ >= std::chrono::milliseconds(options_.replan_period_ms);
    const bool may_replan =
        now - planned_at_ >= std::chrono::milliseconds(options_.min_replan_period_ms);
    const bool due = follower_.empty() || stale ||
                     (may_replan && planner::pathBlocked(cost_, follower_.path()));
    if (due) {
        planned_at_ = now;
        if (!planPath(snapshot)) {
            // No route now, and unlike exploring there is no second candidate to
            // fall back on. Say so and stop rather than sit there looking like
            // the robot is still on its way.
            unreachable_ = true;
            have_goal_ = false;
            follower_.clear();
            std::printf("[goto] no route to (%+.2f, %+.2f)\n", static_cast<double>(target_.x),
                        static_cast<double>(target_.y));
            return stop();
        }
    }

    const proto::DriveCommand command = follower_.step(steering_pose, options_, cost_);
    if (follower_.arrived()) {
        arrived_ = true;
        follower_.clear();
        const auto seconds =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - started_at_).count();
        std::printf("[goto] arrived at (%+.2f, %+.2f) after %.1f s\n",
                    static_cast<double>(goal_.x), static_cast<double>(goal_.y),
                    static_cast<double>(seconds) / 1000.0);
    }
    return command;
}
