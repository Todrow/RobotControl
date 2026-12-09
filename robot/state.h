#pragma once
// The blackboard: everything one thread produces and another consumes.
//
// Each slot has exactly one writer and holds only the latest value -- an old
// scan or a stale camera setpoint is worthless, so nothing queues up behind a
// slow reader. That is what lets the lidar run at 10 Hz, SLAM at its own pace,
// the control loop at command rate and telemetry at 10 Hz without any of them
// waiting on another.
//
// Nothing here talks to hardware, to sockets or to the operator. Modules that
// do take a reference to this and to RobotOptions, never to each other.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "protocol.h"
#include "control/auto/map_types.h"
#include "control/safety/drive_gate.h"
#include "control/safety/obstacle_check.h"
#include "systems/rpi/lidar/lidar_distances.h"
#include "systems/rpi/lidar/scan.h"

// Who is driving. The control loop is the only writer of `mode`: a button or a
// tap on the operator side is a *request* (RobotState::mode_requested), never
// the mode itself, so there is one place that decides and one place that acts.
enum class ControlMode : uint8_t {
    Manual = 0,
    Explore = 1,
    Goto = 2,
    Return = 3,
};

// Latest obstacle verdict: the lidar thread writes, the control loop and
// telemetry read.
class ObstacleState {
public:
    // Acquisition updates measured closing speeds. forCommand() also includes
    // requested speed immediately and publishes the same verdict to telemetry.
    // A blocked command retains its stopping envelope until it is released or
    // changed: holding full throttle cannot make the robot judder into a wall.
    void update(const LidarDistances& distances, const BrakingZone& zone, float commanded_mm_s,
                proto::Direction commanded_direction,
                std::chrono::steady_clock::time_point stamp = std::chrono::steady_clock::now(),
                const LidarDistances* turning = nullptr) {
        SectorSpeeds closing{};  // zero-initialised: "gap steady" until proven otherwise
        const float dt =
            have_prev_ ? std::chrono::duration<float>(stamp - prev_time_).count() : 0.0f;
        // A gap in the scan stream (lidar reopened, thread stalled) makes the
        // difference meaningless and would fake a huge speed: drop the running
        // estimate and re-seed from the next pair. The upper bound clears the
        // slowest supported lidar period (1 s) with scheduling headroom.
        if (have_prev_ && dt > 0.005f && dt < 1.5f) {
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
        if (have_prev_ && dt > .005f && dt < 1.5f &&
            std::isfinite(turn_min) && std::isfinite(previous_turn_min_))
            turn_closing = std::max(0.0f, (previous_turn_min_ - turn_min) / dt);
        previous_turn_min_ = turn_min;


        prev_distances_ = distances;
        prev_time_ = stamp;
        have_prev_ = true;

        std::lock_guard<std::mutex> lock(mutex_);
        const auto driven_demand = sectorsDrivenInto(demand_.direction);
        for (int s = 0; s < proto::SECTOR_COUNT; ++s)
            if (driven_demand & sectorBit(s))
                closing[s] = std::max(closing[s], demand_.speed * zone.max_speed_mm_s);
        turn_distances_ = turning ? *turning : distances;
        turn_closing_ = turn_closing;
        auto verdict_speeds = closing;
        if (turns(demand_.direction)) verdict_speeds.fill(turn_closing);
        if (!pivot(demand_.direction))
            for (int s = 0; s < proto::SECTOR_COUNT; ++s)
                if (driven_demand & sectorBit(s))
                    verdict_speeds[s] = std::max(verdict_speeds[s], demand_.speed * zone.max_speed_mm_s);
        statuses_ = evaluate(turns(demand_.direction) ? turn_distances_ : distances, zone, verdict_speeds);
        distances_ = distances;
        closing_ = closing;
        updated_at_ = stamp;
        have_sample_ = true;
    }

    // Anything older than max_age reads as Unknown. A lidar thread that died or
    // hung inside its driver would otherwise keep serving its last verdict
    // forever, and a stale "clear" is exactly the reading that drives a robot
    // into a wall through the drive gate.
    SectorStatuses statuses(std::chrono::milliseconds max_age) const {
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!have_sample_ || now - updated_at_ > max_age) return unknownStatuses();
        return statuses_;
    }

    SectorStatuses forCommand(const proto::DriveCommand& command, const BrakingZone& zone,
                              std::chrono::milliseconds max_age) {
        std::lock_guard<std::mutex> lock(mutex_);
        demand_ = command;
        if (!have_sample_ || std::chrono::steady_clock::now() - updated_at_ > max_age)
            return unknownStatuses();
        auto closing = closing_;
        if (turns(command.direction)) closing.fill(turn_closing_);
        const auto driven = sectorsDrivenInto(command.direction);
        for (int s = 0; s < proto::SECTOR_COUNT; ++s)
            if (!pivot(command.direction) && (driven & sectorBit(s)))
                closing[s] = std::max(closing[s], command.speed * zone.max_speed_mm_s);
        statuses_ = evaluate(turns(command.direction) ? turn_distances_ : distances_, zone, closing);
        return statuses_;
    }

private:
    static bool pivot(proto::Direction d) { return d == proto::Direction::LEFT || d == proto::Direction::RIGHT; }
    proto::DriveCommand demand_{proto::Direction::STOP, 0.0f};
    static bool turns(proto::Direction d) {
        return d != proto::Direction::STOP && d != proto::Direction::FORWARD && d != proto::Direction::BACKWARD;
    }
    LidarDistances turn_distances_;
    float previous_turn_min_ = std::numeric_limits<float>::infinity(); // acquisition thread only
    float turn_closing_ = 0.0f;
    LidarDistances distances_;
    SectorSpeeds closing_{};
    // How much of a fresh derivative to trust each scan: lower is smoother but
    // lags a real approach; 0.4 keeps the response within a couple of scans.
    static constexpr float kSpeedSmoothing = 0.4f;

    mutable std::mutex mutex_;
    SectorStatuses statuses_ = unknownStatuses();
    std::chrono::steady_clock::time_point updated_at_{};
    bool have_sample_ = false;

    // Touched only by update(), i.e. only by the lidar thread -- outside the
    // mutex, which guards just the published verdict above.
    LidarDistances prev_distances_{};
    std::chrono::steady_clock::time_point prev_time_{};
    bool have_prev_ = false;
    SectorSpeeds closing_ema_{};
};

// Full revolutions from the lidar, for SLAM only. Separate from ObstacleState on
// purpose: that one is the safety path and must keep working even if nothing
// ever reads this.
class ScanState {
public:
    using Clock = std::chrono::steady_clock;

    // Written only by the lidar thread.
    void publish(LaserScan scan) {
        std::lock_guard<std::mutex> lock(mutex_);
        scan_ = std::move(scan);
    }

    // Hands over the scan only if it is newer than the one the caller last saw,
    // so SLAM never matches the same revolution twice and never spins on an
    // empty queue. Pass a default-constructed time_point to take whatever is
    // there.
    bool since(Clock::time_point after, LaserScan& out) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (scan_.points.empty() || scan_.stamp <= after) return false;
        out = scan_;
        return true;
    }

private:
    mutable std::mutex mutex_;
    LaserScan scan_;
};

// Latest fused MPU/compass yaw heading off the ESP32, single most-recent sample. The
// control loop parses it from the same UART line that carries drive commands
// (DriveController::takeYawHeadingDeg) and drops it here; the SLAM thread
// reads it once per revolution to seed the rotation search -- see
// control/auto/slam.cpp. There is deliberately no history: SLAM only ever
// needs "the latest we know", and it keeps its own baseline to difference
// against between one accepted scan and the next.
class ImuState {
public:
    using Clock = std::chrono::steady_clock;

    // Written only by the control loop thread.
    void publish(float yaw_heading_deg) {
        std::lock_guard<std::mutex> lock(mutex_);
        yaw_heading_deg_ = yaw_heading_deg;
        updated_at_ = Clock::now();
        have_sample_ = true;
    }

    // Empty if the ESP32 has never reported a heading, or has gone quiet for
    // longer than max_age -- a stale reading would seed SLAM with a rotation
    // the robot never actually made.
    std::optional<float> yawHeadingDeg(std::chrono::milliseconds max_age) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!have_sample_ || Clock::now() - updated_at_ > max_age) return std::nullopt;
        return yaw_heading_deg_;
    }

private:
    mutable std::mutex mutex_;
    float yaw_heading_deg_ = 0.0f;
    Clock::time_point updated_at_{};
    bool have_sample_ = false;
};

// What SLAM knows. Published as an immutable snapshot behind a shared_ptr: the
// grid is 160 KB, and copying that under a lock on every planner cycle would
// stall SLAM for no reason. A reader takes the pointer in nanoseconds and then
// works on its own frozen copy for as long as it likes.
class MapState {
public:
    // Written only by the SLAM thread.
    void publish(std::shared_ptr<const MapSnapshot> snapshot) {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_ = std::move(snapshot);
    }

    // Forget the published map. Called when SLAM is reset: the old snapshot is
    // expressed in a frame that no longer exists, and serving it until the next
    // scan arrives would hand the planner a pose from the previous world.
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_.reset();
    }

    // Null until SLAM has produced its first map.
    std::shared_ptr<const MapSnapshot> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return snapshot_;
    }

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const MapSnapshot> snapshot_;
};

// What autonomy wants the robot to do. The explorer writes, the control loop
// reads -- and the control loop still runs it through the safety gate, exactly
// like an operator command.
class AutonomyState {
public:
    using Clock = std::chrono::steady_clock;

    // Written only by the explorer thread.
    void publish(const proto::DriveCommand& command) {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        command_ = command;
        updated_at_ = now;
        have_command_ = true;
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        have_command_ = false;
    }

    // STOP when the explorer has gone quiet for longer than max_age. An
    // autonomy thread that hung must not leave the robot driving on its last
    // command; this is the same reasoning as the lidar staleness cutoff.
    proto::DriveCommand command(std::chrono::milliseconds max_age) const {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!have_command_ || now - updated_at_ > max_age)
            return {proto::Direction::STOP, 0.0f};
        return command_;
    }

private:
    mutable std::mutex mutex_;
    proto::DriveCommand command_{proto::Direction::STOP, 0.0f};
    Clock::time_point updated_at_{};
    bool have_command_ = false;
};

// A place the operator tapped on the map. Written by the map channel, taken by
// the autonomy thread.
//
// Latched, not queued: if two taps arrive between two autonomy cycles, the
// second one is the one the operator wants. A queue would send the robot to a
// place it has already been told to forget about.
class GoalRequest {
public:
    void post(const WorldPoint& point) {
        std::lock_guard<std::mutex> lock(mutex_);
        point_ = point;
        pending_ = true;
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = false;
    }

    // True once per posted point, and only for the newest one.
    bool take(WorldPoint& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pending_) return false;
        out = point_;
        pending_ = false;
        return true;
    }

private:
    mutable std::mutex mutex_;
    WorldPoint point_;
    bool pending_ = false;
};

// Where autonomy is heading and how it means to get there.
struct AutonomyPlan {
    bool have_goal = false;
    WorldPoint goal;
    std::vector<WorldPoint> path;
};

// Written by the autonomy thread, read by the map channel. Sent to the operator
// because a robot that turns away from its goal to get round a wall looks broken
// until you can see the route it is following.
class PlanState {
public:
    void publish(AutonomyPlan next) {
        std::lock_guard<std::mutex> lock(mutex_);
        plan_ = std::move(next);
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        plan_ = AutonomyPlan{};
    }

    AutonomyPlan get() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return plan_;
    }

private:
    mutable std::mutex mutex_;
    AutonomyPlan plan_;
};

struct RobotState {
    std::atomic<uint64_t> measurement_requested{0};
    std::atomic<uint64_t> measurement_completed{0};
    std::atomic<uint64_t> measurement_failed{0};
    std::atomic<float> light_value{proto::UNKNOWN_TELEMETRY_VALUE};
    std::atomic<int> light_millivolts{-1};
    std::atomic<int64_t> light_stamp_ns{0};
    std::atomic<int64_t> measurement_ready_after_ns{0};
    std::atomic<int64_t> measurement_hold_until_ns{0};
    std::atomic<int64_t> measurement_deadline_ns{0};
    void publishLightSample(int raw, int millivolts) {
        const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        light_value.store(static_cast<float>(raw));
        light_millivolts.store(millivolts);
        light_stamp_ns.store(stamp);
        const auto request = measurement_requested.load();
        const auto deadline = measurement_deadline_ns.load();
        if (request > measurement_failed.load() && stamp >= measurement_ready_after_ns.load() &&
            (deadline == 0 || stamp <= deadline)) measurement_completed.store(request);
    }
    std::atomic<bool> running{true};
    std::atomic<bool> failed{false};

    std::atomic<bool> command_link_up{false};
    std::atomic<bool> return_available{false};
    std::atomic<int> video_quality{0}; // 0 normal, 1 reduced, 2 minimum

    ObstacleState obstacles;  // lidar -> control loop, telemetry
    ScanState scans;          // lidar -> SLAM
    ImuState imu;             // ESP32 gyro (via drive UART) -> SLAM
    MapState map;             // SLAM  -> explorer, map channel
    AutonomyState autonomy;   // explorer -> control loop

    GoalRequest goal_request;  // map channel -> autonomy
    PlanState plan;            // autonomy  -> map channel

    // Set by the map channel, consumed by the SLAM thread: throw the map away
    // and start again from where the robot is standing.
    //
    // A flag rather than a call, because only the SLAM thread may touch the grid
    // -- a reset performed from the socket thread would be rewriting the map out
    // from under a scan being matched against it.
    std::atomic<bool> slam_reset_requested{false};

    // Operator asks (map channel), control loop decides and publishes. Autonomy
    // also asks, for the one thing only it can know: that it has arrived, or
    // that there is no route, and the robot should be handed back.
    std::atomic<ControlMode> mode_requested{ControlMode::Manual};
    std::atomic<ControlMode> mode{ControlMode::Manual};

    // The command the control loop last ALLOWED through to the drive: magnitude
    // 0..1 (0 for STOP) and the heading that went with it. Written by the control
    // loop, read by the lidar thread, where they feed the speed-scaled braking
    // zone as a floor -- so the red zone widens the moment speed is asked for
    // rather than a scan later, but only in the sectors being driven into, and
    // only while the drive is really running. See ObstacleState::update for why
    // these have to be the allowed command rather than the requested one.
    std::atomic<float> drive_speed{0.0f};
    std::atomic<proto::Direction> drive_direction{proto::Direction::STOP};
    std::atomic<int64_t> last_drive_motion_ns{0}; // command activity, not measured odometry

    // Written by the control loop after a successful servo write, read by
    // telemetry: what the camera was actually commanded to, not what was asked.
    void setAppliedCamera(const proto::CameraState& camera) {
        std::lock_guard<std::mutex> lock(camera_mutex_);
        applied_camera_ = camera;
    }
    void clearAppliedCamera() {
        setAppliedCamera({proto::UNKNOWN_TELEMETRY_VALUE, proto::UNKNOWN_TELEMETRY_VALUE});
    }
    proto::CameraState appliedCamera() const {
        std::lock_guard<std::mutex> lock(camera_mutex_);
        return applied_camera_;
    }

    // A worker that cannot continue stops the whole robot rather than leaving
    // the others running against half-initialized hardware.
    void abort() {
        failed.store(true);
        running.store(false);
    }

private:
    mutable std::mutex camera_mutex_;
    proto::CameraState applied_camera_{proto::UNKNOWN_TELEMETRY_VALUE,
                                       proto::UNKNOWN_TELEMETRY_VALUE};
};

// With no explicit destination, video follows the active command connection.
class VideoTarget {
public:
    explicit VideoTarget(std::string fixed_host) : fixed_host_(std::move(fixed_host)) {}
    void setPeer(const std::string& peer) {
        std::lock_guard<std::mutex> lock(mutex_);
        peer_ = peer;
    }
    void clearPeer() {
        std::lock_guard<std::mutex> lock(mutex_);
        peer_.clear();
    }
    std::string host() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return fixed_host_.empty() ? peer_ : fixed_host_;
    }

private:
    const std::string fixed_host_;
    mutable std::mutex mutex_;
    std::string peer_;
};
