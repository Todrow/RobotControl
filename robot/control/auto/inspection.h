#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>

#include "control/auto/map_types.h"
#include "tuning.h"
#include "protocol.h"

class Inspection {
public:
    using Clock = std::chrono::steady_clock;
    enum class Phase { Outbound, Settling, Measure, Turn, Home, Done };
    void start(const Pose2D& pose, Clock::time_point now, float distance_m,
               float home_tolerance_m = tuning::inspection::home_tolerance_m) {
        origin_ = pose;
        phase_ = Phase::Outbound;
        since_ = now;
        distance_m_ = distance_m;
        home_tolerance_m_ = home_tolerance_m;
        measurement_failed_ = false;
    }
    Phase phase() const { return phase_; }
    WorldPoint origin() const { return {origin_.x, origin_.y}; }
    bool finished() const { return phase_ == Phase::Done; }
    bool measurementFailed() const { return measurement_failed_; }
    static std::chrono::seconds outboundBudget(float distance_m) {
        return std::chrono::seconds(std::max(tuning::inspection::min_outbound_s,
            static_cast<int>(std::ceil(tuning::inspection::outbound_s_per_m * distance_m))));
    }

    // A blocked outbound direction triggers a stationary measurement early.
    // Missing lidar/localisation stops upstream; it cannot trigger a measurement.
    proto::DriveCommand step(const Pose2D& pose, Clock::time_point now, float speed,
                             bool obstacle, bool measured) {
        const float travelled = std::hypot(pose.x-origin_.x, pose.y-origin_.y);
        if (phase_ == Phase::Outbound) {
            if (obstacle || travelled >= distance_m_ || now - since_ >= outboundBudget(distance_m_)) {
                phase_ = Phase::Settling;
                since_ = now;
                return stop();
            }
            return steer(wrap(origin_.theta-pose.theta), speed);
        }
        if (phase_ == Phase::Settling) {
            if (now-since_ >= std::chrono::seconds(tuning::inspection::settle_s)) {
                phase_ = Phase::Measure;
                since_ = now;
            }
            return stop();
        }
        if (phase_ == Phase::Measure) {
            if (measured || now-since_ >= std::chrono::seconds(tuning::inspection::measurement_s)) {
                measurement_failed_ = !measured;
                phase_ = Phase::Turn; since_ = now;
            }
            return stop();
        }
        if (phase_ == Phase::Turn) {
            const float error = wrap(origin_.theta + kPi-pose.theta);
            if (std::fabs(error) > tuning::inspection::home_heading_rad)
                return {error > 0 ? proto::Direction::LEFT : proto::Direction::RIGHT, speed};
            phase_ = Phase::Home;
        }
        if (phase_ == Phase::Home) {
            if (travelled < home_tolerance_m_) { phase_ = Phase::Done; return stop(); }
            const float error = wrap(std::atan2(origin_.y-pose.y, origin_.x-pose.x)-pose.theta);
            return steer(error, speed);
        }
        return stop();
    }
private:
    static constexpr float kPi = 3.14159265358979f;
    static float wrap(float a) { return std::remainder(a, 2*kPi); }
    static proto::DriveCommand stop() { return {proto::Direction::STOP, 0}; }
    static proto::DriveCommand steer(float e, float speed) {
        if (std::fabs(e) > tuning::inspection::pivot_rad) return {e > 0 ? proto::Direction::LEFT : proto::Direction::RIGHT, speed};
        if (std::fabs(e) > tuning::inspection::arc_rad) return {e > 0 ? proto::Direction::FORWARD_LEFT : proto::Direction::FORWARD_RIGHT, speed};
        return {proto::Direction::FORWARD, speed};
    }
    Pose2D origin_;
    Phase phase_ = Phase::Done;
    Clock::time_point since_{};
    float distance_m_ = tuning::inspection::distance_m;
    float home_tolerance_m_ = tuning::inspection::home_tolerance_m;
    bool measurement_failed_ = false;
};
