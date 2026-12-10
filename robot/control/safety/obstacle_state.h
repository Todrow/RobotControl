#pragma once

#include "map_protocol.h"
#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>

#include "control/safety/drive_gate.h"
#include "tuning.h"
#include "control/safety/obstacle_check.h"
#include "control/safety/straight_clearance.h"
#include "systems/rpi/lidar/lidar_distances.h"

enum class DriveClearance { Clear, Blocked, Unknown };

// Latest obstacle verdict: the lidar thread writes, the control loop and
// telemetry read.
class ObstacleState {
public:
    void setClearancePercent(uint16_t percent) { clearance_percent_.store(percent); }

    mapproto::StopZones stopZones(const RobotFootprint& hull, const BrakingZone& zone,
                                 std::chrono::milliseconds max_age) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!fresh(std::chrono::steady_clock::now(), max_age) || !straight_travel_) return {};
        const auto speed = demand_.speed;
        const auto brake = [&](size_t i) {
            const bool driven = demand_.direction == (i ? proto::Direction::BACKWARD : proto::Direction::FORWARD);
            const float floor = driven ? speed * zone.max_speed_mm_s : 0.0f;
            return (thresholdsFor(zone, std::max(floor, straight_travel_->closing_mm_s[i])).red_mm
                    - zone.red_base_mm) / 1000.0f;
        };
        const bool arc = turns(demand_.direction) && !pivot(demand_.direction);
        const float turn = arc ? scaledThresholds(zone, std::max(turn_closing_, speed * zone.max_speed_mm_s)).red_mm :
                                 pivotThresholds(zone, pivot(demand_.direction) ? speed : 0.0f).red_mm;
        return {hull.front_m, hull.back_m, hull.half_width_m, zone.red_base_mm * scale_ / 1000.0f,
                brake(0), brake(1), hull.radiusM() + turn / 1000.0f};
    }
    // The lidar thread estimates closing speed and stores one coherent sample.
    void update(const LidarDistances& distances, const BrakingZone& zone, float commanded_mm_s,
                proto::Direction commanded_direction,
                std::chrono::steady_clock::time_point stamp = std::chrono::steady_clock::now(),
                const LidarDistances* turning = nullptr,
                const LaserScan* scan = nullptr, RobotFootprint hull = {}) {
        const float dt =
            have_prev_ ? std::chrono::duration<float>(stamp - prev_time_).count() : 0.0f;
        const bool consecutive = have_prev_ && dt > tuning::safety::min_closing_interval_s &&
                                 dt < tuning::safety::max_closing_interval_s;
        std::optional<StraightTravel> travel;
        const float scale = clearance_percent_.load() / 100.0f;
        if (scan) {
            travel.emplace();
            travel->distance_mm = {straightTravelMm(*scan, false, hull, zone.red_base_mm * scale),
                                   straightTravelMm(*scan, true, hull, zone.red_base_mm * scale)};
            for (size_t i = 0; i < travel->distance_mm.size(); ++i) {
                const float distance = travel->distance_mm[i];
                const float previous = previous_straight_mm_[i];
                if (consecutive && scale == previous_scan_scale_ && !turns(commanded_direction) &&
                    std::isfinite(distance) && std::isfinite(previous)) {
                    travel->closing_mm_s[i] = std::max(0.0f, (previous - distance) / dt);
                }
                previous_straight_mm_[i] = distance;
            }
        } else {
            previous_straight_mm_.fill(std::numeric_limits<float>::infinity());
        }

        previous_scan_scale_ = scale;
        SectorSpeeds closing{};
        if (consecutive) {
            for (size_t s = 0; s < proto::SECTOR_COUNT; ++s) {
                const float d_now = distanceAt(distances, static_cast<int>(s));
                const float d_prev = distanceAt(prev_distances_, static_cast<int>(s));
                float raw = 0.0f;
                if (std::isfinite(d_now) && d_now > 0.0f && std::isfinite(d_prev) && d_prev > 0.0f)
                    raw = (d_prev - d_now) / dt;  // > 0 when the gap is shrinking
                // The nearest point in a 60-degree wedge hops between scans, so
                // the raw derivative is noisy: smooth it before it drives STOP.
                closing_ema_[s] = kSpeedSmoothing * raw + (1.0f - kSpeedSmoothing) * closing_ema_[s];
                closing[s] = closing_ema_[s];
            }
        } else {
            closing_ema_.fill(0.0f);
        }
        const float floor = commanded_mm_s > 0.0f ? commanded_mm_s : 0.0f;
        const unsigned driven = sectorsDrivenInto(commanded_direction);
        for (int sector = 0; sector < proto::SECTOR_COUNT; ++sector) {
            if ((driven & sectorBit(sector)) == 0) continue;
            float& c = closing[static_cast<size_t>(sector)];
            c = std::max(c, floor);
        }

        // Sector minima jump during rotation even beside a static wall. The
        // minimum gap around the WHOLE swept circle is invariant under a pure
        // pivot, and measures real closing without that artificial derivative.
        const auto& turn_ranges = turning ? *turning : distances;
        float turn_min = std::numeric_limits<float>::infinity();
        for (int s = 0; s < proto::SECTOR_COUNT; ++s) {
            const float d = distanceAt(turn_ranges, s);
            if (std::isfinite(d)) turn_min = std::min(turn_min, d);
        }
        float turn_closing = 0.0f;
        if (consecutive && std::isfinite(turn_min) && std::isfinite(previous_turn_min_))
            turn_closing = std::max(0.0f, (previous_turn_min_ - turn_min) / dt);
        previous_turn_min_ = turn_min;
        prev_distances_ = distances;
        prev_time_ = stamp;
        have_prev_ = true;

        std::lock_guard<std::mutex> lock(mutex_);
        scale_ = scale;
        turn_distances_ = turn_ranges;
        have_turn_geometry_ = turning != nullptr;
        turn_closing_ = turn_closing;
        distances_ = distances;
        straight_travel_ = travel;
        closing_ = closing;
        updated_at_ = stamp;
        have_sample_ = true;
        statuses_ = classifySectors(demand_, zone);
    }

    // Anything older than max_age reads as Unknown. A lidar thread that died or
    // hung inside its driver would otherwise keep serving its last verdict
    // forever, and a stale "clear" is exactly the reading that drives a robot
    // into a wall through the drive gate.
    SectorStatuses statuses(std::chrono::milliseconds max_age) const {
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!fresh(now, max_age)) return unknownStatuses();
        return statuses_;
    }

    SectorStatuses forCommand(const proto::DriveCommand& command, const BrakingZone& zone,
                              std::chrono::milliseconds max_age,
                              std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        demand_ = command;
        if (!fresh(now, max_age)) return unknownStatuses();
        statuses_ = classifySectors(command, zone);
        return statuses_;
    }

    DriveClearance clearance(const proto::DriveCommand& command, const BrakingZone& zone,
                             std::chrono::milliseconds max_age, float extra_mm = 0,
                             std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) const {
        if (command.direction == proto::Direction::STOP || command.speed <= 0.0f)
            return DriveClearance::Clear;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!fresh(now, max_age)) return DriveClearance::Unknown;
        const auto driven = sectorsDrivenInto(command.direction);
        const auto& ranges = turns(command.direction) ? turn_distances_ : distances_;
        for (int s = 0; s < proto::SECTOR_COUNT; ++s) {
            if (!(driven & sectorBit(s))) continue;
            const float distance = distanceAt(ranges, s);
            if (!std::isfinite(distance) || distance <= 0.0f) return DriveClearance::Unknown;
        }
        if (straight_travel_ && !turns(command.direction)) {
            const auto i = command.direction == proto::Direction::BACKWARD ? 1u : 0u;
            const float closing = std::max(straight_travel_->closing_mm_s[i],
                                           command.speed * zone.max_speed_mm_s);
            const float brake_mm = thresholdsFor(zone, closing).red_mm - zone.red_base_mm;
            return straight_travel_->distance_mm[i] <= brake_mm + extra_mm ?
                DriveClearance::Blocked : DriveClearance::Clear;
        }
        const bool stationary_turn = pivot(command.direction);
        const bool geometric_pivot = stationary_turn && have_turn_geometry_;
        const auto turn_thresholds = pivotThresholds(zone, command.speed);
        for (int s = 0; s < proto::SECTOR_COUNT; ++s) {
            if (!(driven & sectorBit(s))) continue;
            float closing = turns(command.direction) ? turn_closing_ : closing_[s];
            if (!stationary_turn) closing = std::max(closing, command.speed * zone.max_speed_mm_s);
            const auto thresholds = geometric_pivot ? turn_thresholds : scaledThresholds(zone, closing);
            if (distanceAt(ranges, s) <= thresholds.red_mm + extra_mm)
                return DriveClearance::Blocked;
        }
        return DriveClearance::Clear;
    }

private:
    std::atomic<uint16_t> clearance_percent_{100};
    float scale_ = 1.0f; // applied to the scan held under mutex_
    ObstacleThresholds scaledThresholds(const BrakingZone& zone, float closing) const {
        auto result = thresholdsFor(zone, closing);
        const float extra = zone.red_base_mm * (scale_ - 1.0f);
        return {result.red_mm + extra, result.yellow_mm + extra};
    }
    struct StraightTravel {
        std::array<float, 2> distance_mm{};
        std::array<float, 2> closing_mm_s{};
    };

    static bool pivot(proto::Direction direction) {
        return direction == proto::Direction::LEFT || direction == proto::Direction::RIGHT;
    }

    bool fresh(std::chrono::steady_clock::time_point now, std::chrono::milliseconds max_age) const {
        return have_sample_ && now >= updated_at_ && now - updated_at_ <= max_age;
    }

    ObstacleThresholds pivotThresholds(const BrakingZone& zone, float speed) const {
        // A pure pivot stays inside the same ring at every heading. Keep a
        // separate allowance for scrub and braking of an approaching object.
        // The allowance grows with the requested motor power.
        constexpr float kPivotClearanceMm = tuning::safety::pivot_clearance_mm;
        constexpr float kPivotSpeedAllowanceMm = tuning::safety::pivot_speed_margin_mm;
        const float brake_mm = thresholdsFor(zone, turn_closing_).red_mm - zone.red_base_mm;
        const float red_mm = (kPivotClearanceMm + kPivotSpeedAllowanceMm * speed) * scale_ + brake_mm;
        return {red_mm, red_mm + zone.yellow_margin_mm};
    }

    SectorStatuses classifySectors(const proto::DriveCommand& command, const BrakingZone& zone) const {
        if (pivot(command.direction) && have_turn_geometry_)
            return evaluate(turn_distances_, pivotThresholds(zone, command.speed));
        const bool turning = turns(command.direction);
        auto closing = closing_;
        if (turning) closing.fill(turn_closing_);
        const auto driven = sectorsDrivenInto(command.direction);
        for (int s = 0; s < proto::SECTOR_COUNT; ++s) {
            if (!pivot(command.direction) && (driven & sectorBit(s)))
                closing[s] = std::max(closing[s], command.speed * zone.max_speed_mm_s);
        }
        SectorStatuses result;
        for (int s = 0; s < proto::SECTOR_COUNT; ++s)
            result[s] = classify(distanceAt(turning ? turn_distances_ : distances_, s),
                                 scaledThresholds(zone, closing[s]));
        return result;
    }

    proto::DriveCommand demand_{proto::Direction::STOP, 0.0f};
    static bool turns(proto::Direction d) {
        return d != proto::Direction::STOP && d != proto::Direction::FORWARD && d != proto::Direction::BACKWARD;
    }
    LidarDistances turn_distances_;
    bool have_turn_geometry_ = false;
    float previous_turn_min_ = std::numeric_limits<float>::infinity(); // acquisition thread only
    float turn_closing_ = 0.0f;
    LidarDistances distances_;
    std::optional<StraightTravel> straight_travel_;
    SectorSpeeds closing_{};
    // How much of a fresh derivative to trust each scan: lower is smoother but
    // lags a real approach; 0.4 keeps the response within a couple of scans.
    static constexpr float kSpeedSmoothing = tuning::safety::closing_smoothing;

    mutable std::mutex mutex_;
    SectorStatuses statuses_ = unknownStatuses();
    std::chrono::steady_clock::time_point updated_at_{};
    bool have_sample_ = false;

    // Touched only by update(), i.e. only by the lidar thread -- outside the
    // mutex, which guards just the published verdict above.
    LidarDistances prev_distances_{};
    std::chrono::steady_clock::time_point prev_time_{};
    bool have_prev_ = false;
    float previous_scan_scale_ = 1.0f;
    SectorSpeeds closing_ema_{};
    std::array<float, 2> previous_straight_mm_{std::numeric_limits<float>::infinity(),
                                               std::numeric_limits<float>::infinity()};
};
