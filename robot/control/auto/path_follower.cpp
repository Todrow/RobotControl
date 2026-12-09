#include "control/auto/path_follower.h"
#include "tuning.h"

#include <cmath>
#include <utility>

namespace {

constexpr float kPi = 3.14159265358979f;

float wrapAngle(float radians) noexcept {
    while (radians > kPi) radians -= 2.0f * kPi;
    while (radians < -kPi) radians += 2.0f * kPi;
    return radians;
}

proto::DriveCommand stop() noexcept { return {proto::Direction::STOP, 0.0f}; }

float distanceTo(const Pose2D& pose, const WorldPoint& point) noexcept {
    const float dx = point.x - pose.x;
    const float dy = point.y - pose.y;
    return std::sqrt(dx * dx + dy * dy);
}

}  // namespace

void PathFollower::setPath(std::vector<WorldPoint> path, const WorldPoint& goal) {
    path_ = std::move(path);
    goal_ = goal;
    next_ = 0;
    arrived_ = false;
}

void PathFollower::clear() {
    path_.clear();
    next_ = 0;
    arrived_ = false;
}

proto::DriveCommand PathFollower::step(const Pose2D& pose, const AutonomyOptions& options) {
    if (path_.empty()) return stop();

    // Arrival is checked against the goal first, before the route is consulted.
    // It used to fall out of the lookahead instead -- the robot was "there" once
    // every remaining waypoint sat inside the lookahead radius -- which made the
    // tolerance a side effect of a steering constant, invisible to anyone
    // reading options.h and impossible to set for one mode without moving the
    // other.
    if (distanceTo(pose, goal_) <= options.goal_tolerance_m) {
        arrived_ = true;
        return stop();
    }

    // Drop waypoints already behind us, then aim at the first one far enough
    // ahead to steer by.
    while (next_ < path_.size() && distanceTo(pose, path_[next_]) < kLookaheadM) ++next_;
    if (next_ >= path_.size()) {
        // The route ran out without the goal being reached: the plan stopped
        // short, or the pose slid while driving it. Say so rather than claiming
        // arrival -- the caller re-plans, and a false arrival would have it pick
        // a different goal from a place it never got to.
        return stop();
    }

    const float dx = path_[next_].x - pose.x;
    const float dy = path_[next_].y - pose.y;
    const float bearing = wrapAngle(std::atan2(dy, dx) - pose.theta);
    const float degrees = bearing * 180.0f / kPi;

    // Turning in place first, then arcing, then straight. Pivoting costs a
    // moment but keeps the robot off the wall it would otherwise clip while
    // swinging round; arcs are for fine corrections only.
    if (std::fabs(degrees) > options.turn_in_place_deg)
        return {degrees > 0.0f ? proto::Direction::LEFT : proto::Direction::RIGHT, options.speed};
    if (std::fabs(degrees) > tuning::planner::arc_turn_deg)
        return {degrees > 0.0f ? proto::Direction::FORWARD_LEFT : proto::Direction::FORWARD_RIGHT,
                options.speed};
    return {proto::Direction::FORWARD, options.speed};
}
