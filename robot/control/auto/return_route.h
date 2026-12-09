#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "control/auto/map_types.h"
#include "tuning.h"
#include "protocol.h"

// Retrace accepted lidar poses. No command integration or fake wheel odometry.
// A lost localisation always stops this controller upstream.
class ReturnRoute {
public:
    void clear() { poses_.clear(); active_ = false; }
    void observe(const Pose2D& pose) {
        if (active_) return;
        if (!poses_.empty() && distance(pose, poses_.back()) < tuning::return_route::record_distance_m &&
            std::fabs(wrap(pose.theta - poses_.back().theta)) < tuning::return_route::record_angle_rad) return;
        if (poses_.size() >= tuning::return_route::max_poses) poses_.erase(poses_.begin());
        poses_.push_back(pose);
    }
    void start() { active_ = !poses_.empty(); next_ = poses_.size(); }
    bool available() const { return !poses_.empty(); }
    bool finished() const { return !active_; }
    WorldPoint goal() const {
        if (poses_.empty()) return {};
        return {poses_.front().x, poses_.front().y};
    }
    std::vector<WorldPoint> path() const {
        std::vector<WorldPoint> out;
        for (size_t i = next_; i > 0; --i) out.push_back({poses_[i-1].x, poses_[i-1].y});
        return out;
    }
    proto::DriveCommand step(const Pose2D& pose, float speed) {
        while (active_ && next_ > 0) {
            const auto& target = poses_[next_ - 1];
            if (distance(pose, target) < tuning::return_route::point_tolerance_m) {
                const float yaw_error = wrap(target.theta - pose.theta);
                if (std::fabs(yaw_error) > tuning::return_route::heading_tolerance_rad)
                    return {yaw_error > 0 ? proto::Direction::LEFT : proto::Direction::RIGHT, speed};
                --next_;
                continue;
            }
            const float bearing = wrap(std::atan2(target.y - pose.y, target.x - pose.x) - pose.theta);
            const bool reverse = std::fabs(bearing) > kPi * .5f;
            const float error = reverse ? wrap(bearing - kPi) : bearing;
            if (std::fabs(error) > tuning::return_route::pivot_rad)
                return {error > 0 ? proto::Direction::LEFT : proto::Direction::RIGHT, speed};
            if (std::fabs(error) > tuning::return_route::arc_rad) {
                if (reverse) return {error > 0 ? proto::Direction::BACKWARD_RIGHT :
                                                proto::Direction::BACKWARD_LEFT, speed};
                return {error > 0 ? proto::Direction::FORWARD_LEFT : proto::Direction::FORWARD_RIGHT, speed};
            }
            return {reverse ? proto::Direction::BACKWARD : proto::Direction::FORWARD, speed};
        }
        active_ = false;
        return {proto::Direction::STOP, 0.0f};
    }
private:
    static constexpr float kPi = 3.14159265358979f;
    static float wrap(float a) { return std::remainder(a, 2.0f * kPi); }
    static float distance(const Pose2D& a, const Pose2D& b) { return std::hypot(a.x-b.x, a.y-b.y); }
    std::vector<Pose2D> poses_;
    size_t next_ = 0;
    bool active_ = false;
};
