#include "control/auto/autonomy.h"
#include "tuning.h"

#include <chrono>
#include <cstdio>
#include <utility>

#include "control/auto/inspection.h"
#include "control/auto/return_route.h"
#include "control/auto/goto_point.h"
#include "control/auto/stop_and_scan.h"
#include "control/safety/motion_clearance.h"
#include "systems/rpi/link/socket_utils.h"

namespace {

constexpr auto kCycle = std::chrono::milliseconds(tuning::autonomy::cycle_ms);
constexpr auto kPoseMaxAge = std::chrono::milliseconds(tuning::autonomy::pose_max_age_ms);
constexpr auto kMinimumInspectionBudget = std::chrono::seconds(tuning::inspection::min_mission_s);
constexpr auto kMeasurementTimeout = std::chrono::seconds(tuning::inspection::measurement_s);

proto::DriveCommand stop() noexcept { return {proto::Direction::STOP, 0.0f}; }

// Hand the robot back to the operator. Asking rather than setting the mode
// keeps the control loop the only thing that decides who is driving.
void releaseToOperator(RobotState& state, ControlMode completed_mode) {
    state.mode_requested.compare_exchange_strong(completed_mode, ControlMode::Manual);
}

template <typename Driver>
void publishPlan(RobotState& state, const Driver& driver) {
    AutonomyPlan plan;
    plan.have_goal = driver.haveGoal();
    plan.goal = driver.goal();
    plan.path = driver.path();
    state.plan.publish(std::move(plan));
}

}  // namespace

void runAutonomy(const RobotOptions& options, RobotState& state) {
    Inspection inspection;
    bool inspection_started = false;
    uint64_t measurement = 0;
    net::Clock::time_point inspection_deadline{};
    GotoPoint driver(options.autonomy, options.slam.min_score);
    // Optional stop-and-scan mode for hardware diagnostics.
    StopAndScan pacer;

    ReturnRoute return_route;
    uint64_t route_epoch = 0;
    ControlMode previous = ControlMode::Manual;

    while (state.running.load()) {
        const ControlMode mode = state.mode.load();
        const bool linked = state.command_link_up.load();
        const auto latest = state.map.snapshot();
        if (latest && latest->epoch != route_epoch) {
            return_route.clear();
            route_epoch = latest->epoch;
        }
        if (mode != ControlMode::Return && latest && latest->tracking &&
            net::Clock::now() - latest->stamp < kPoseMaxAge) {
            // Record inspection travel as well as operator and goal-directed travel.
            // No route is seeded before a command connection has ever existed.
            if (linked || return_route.available()) {
                return_route.observe(latest->pose);
            }
        }
        state.return_available.store(return_route.available());

        if (mode != previous) {
            // Every mode change starts from a clean plan. Resuming a route built
            // before the operator took the stick would drive the robot from
            // wherever they left it back along a path that made sense somewhere
            // else.
            if (mode == ControlMode::Return) return_route.start();
            if (previous == ControlMode::Return && mode != ControlMode::Return) return_route.clear();
            if (previous == ControlMode::Explore && mode != ControlMode::Explore) {
                if (measurement > state.measurement_completed.load())
                    state.measurement_failed.store(measurement);
            }
            inspection_started = false;
            measurement = 0;
            driver.reset();
            pacer.reset();
            state.autonomy.clear();
            state.plan.clear();
            if (mode == ControlMode::Explore) {
                inspection_deadline = net::Clock::now() + kMinimumInspectionBudget;
                std::printf("[inspection] started\n");
            }
            previous = mode;
        }

        if (mode == ControlMode::Manual) {
            // Drop a tap nobody is going to act on -- but only once the request
            // has settled too. A tap arrives as a point first and a mode second,
            // and clearing it in the gap between the two would throw away the
            // destination on its way in.
            if (state.mode_requested.load() == ControlMode::Manual) state.goal_request.clear();
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }

        if (mode == ControlMode::Explore && net::Clock::now() >= inspection_deadline) {
            state.autonomy.clear();
            state.plan.clear();
            if (measurement > state.measurement_completed.load())
                state.measurement_failed.store(measurement);
            releaseToOperator(state, mode);
            std::printf("[inspection] stopped: mission timed out\n");
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }

        const auto snapshot = state.map.snapshot();
        if (!snapshot || !snapshot->tracking ||
            !std::isfinite(snapshot->match_score) ||
            snapshot->match_score < options.slam.min_score ||
            net::Clock::now() - snapshot->stamp > kPoseMaxAge) {
            // No recent accepted localisation: hold still until SLAM recovers.
            pacer.reset();
            state.plan.clear();
            state.autonomy.publish(stop());
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }

        Pose2D steering_pose = snapshot->pose;
        steering_pose.theta = static_cast<float>(std::remainder(steering_pose.theta +
            state.imu.rotationSince(snapshot->imu_at_pose, net::Clock::now()), 2.0 * imu::kPi));

        if (mode == ControlMode::Return) {
            state.autonomy.publish(pacer.gate(net::Clock::now(),
                return_route.step(steering_pose, options.autonomy.speed), snapshot));
            state.plan.publish({!return_route.finished(), return_route.goal(), return_route.path()});
            if (return_route.finished()) {
                state.autonomy.publish(stop());
                state.plan.clear();
                releaseToOperator(state, mode);
                std::printf("[return] route exhausted; stopped, waiting for command link\n");
            }
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }
        if (mode == ControlMode::Goto) {
            // A second tap means "not there, here": it replaces the target
            // without going through manual in between.
            WorldPoint tapped;
            if (state.goal_request.take(tapped)) driver.setTarget(tapped);
            if (!driver.haveTarget()) {
                // Asked to drive somewhere with nowhere named. Cannot happen
                // from the map channel, which posts the point before it asks for
                // the mode, so this is a wedged state rather than a race: hand
                // the robot back instead of sitting in it.
                state.autonomy.publish(stop());
                releaseToOperator(state, mode);
                net::sleepUntil(net::Clock::now() + kCycle, state.running);
                continue;
            }

            state.autonomy.publish(
                pacer.gate(net::Clock::now(), driver.step(*snapshot, steering_pose), snapshot));
            publishPlan(state, driver);
            if (driver.arrived() || driver.unreachable()) {
                // Nothing left to do with this target. Sitting in an autonomous
                // mode with no goal would leave the button on the operator
                // screen claiming the robot is driving itself.
                state.autonomy.publish(stop());
                state.plan.clear();
                releaseToOperator(state, mode);
            }
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }

        if (!inspection_started) {
            const int cm = state.inspection_distance_cm.exchange(0);
            const float distance = cm > 0 ? cm / 100.0f : options.inspection_distance_m;
            const auto now = net::Clock::now();
            inspection.start(steering_pose, now, distance);
            inspection_deadline = now + std::max(kMinimumInspectionBudget,
                2 * Inspection::outboundBudget(distance) +
                std::chrono::seconds(tuning::inspection::mission_margin_s));
            inspection_started = true;
        }
        if (inspection.phase() == Inspection::Phase::Measure && measurement == 0) {
            state.measurement_ready_after_ns.store(0); // inspection already settled for a second
            const auto deadline = net::Clock::now() + kMeasurementTimeout;
            state.measurement_deadline_ns.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
                deadline.time_since_epoch()).count());
            measurement = state.measurement_requested.fetch_add(1) + 1;
            std::printf("[inspection] stationary light measurement requested\n");
        }
        bool obstacle = false;
        if (inspection.phase() == Inspection::Phase::Outbound) {
            const auto& hull = options.lidar.footprint;
            const float turn_margin_mm =
                (hull.radiusM() - hull.front_m) * 1000 + tuning::inspection::turn_margin_mm;
            const auto clearance = motionClearance(state, options.lidar,
                {proto::Direction::FORWARD, options.autonomy.speed}, turn_margin_mm);
            if (clearance == DriveClearance::Unknown) {
                state.autonomy.publish(stop());
                net::sleepUntil(net::Clock::now() + kCycle, state.running);
                continue;
            }
            obstacle = clearance == DriveClearance::Blocked;
        }
        const auto before = inspection.phase();
        const auto wanted = inspection.step(steering_pose, net::Clock::now(), options.autonomy.speed,
            obstacle, measurement != 0 && state.measurement_completed.load() >= measurement);
        if (obstacle && before != inspection.phase())
            std::printf("[inspection] obstacle ahead; stopping for measurement and turn\n");
        if (inspection.measurementFailed()) state.measurement_failed.store(measurement);
        state.autonomy.publish(pacer.gate(net::Clock::now(), wanted, snapshot));
        state.plan.publish({!inspection.finished(), inspection.origin(), {inspection.origin()}});
        if (inspection.finished()) {
            state.autonomy.publish(stop());
            state.plan.clear();
            releaseToOperator(state, mode);
            std::printf("[inspection] returned to launch position\n");
        }

        net::sleepUntil(net::Clock::now() + kCycle, state.running);
    }

    state.autonomy.clear();
    state.plan.clear();
}
