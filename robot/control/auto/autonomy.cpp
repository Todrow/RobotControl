#include "control/auto/autonomy.h"

#include <chrono>
#include <cstdio>
#include <utility>

#include "control/auto/inspection.h"
#include "control/auto/return_route.h"
#include "control/auto/goto_point.h"
#include "control/auto/stop_and_scan.h"
#include "systems/rpi/link/socket_utils.h"

namespace {

// Faster than the command period so the control loop always has a fresh
// command, but slow enough that planning does not dominate the processor.
constexpr auto kCycle = std::chrono::milliseconds(50);

proto::DriveCommand stop() noexcept { return {proto::Direction::STOP, 0.0f}; }

// Hand the robot back to the operator. Asking rather than setting the mode
// keeps the control loop the only thing that decides who is driving.
void releaseToOperator(RobotState& state) {
    state.mode_requested.store(ControlMode::Manual);
    state.goal_request.clear();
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
    GotoPoint driver(options.autonomy, options.slam.min_score);
    // The no-odometry crutch: short bursts of motion with a pause between them,
    // so the scans SLAM matches against were taken while the robot was still.
    // Applied to both autonomous modes -- they steer through the same
    // PathFollower and smear the map in exactly the same way. Delete this and
    // its three uses below to get continuous driving back.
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
            net::Clock::now() - latest->stamp < std::chrono::milliseconds(500)) {
            // Keep the route through an intentionally offline exploration too.
            // No route is seeded before a command connection has ever existed.
            if (linked || return_route.available()) return_route.observe(latest->pose);
        }
        state.return_available.store(return_route.available());

        if (mode != previous) {
            // Every mode change starts from a clean plan. Resuming a route built
            // before the operator took the stick would drive the robot from
            // wherever they left it back along a path that made sense somewhere
            // else.
            if (mode == ControlMode::Return) return_route.start();
            if (previous == ControlMode::Return && mode != ControlMode::Return) return_route.clear();
            inspection_started = false;
            measurement = 0;
            driver.reset();
            pacer.reset();
            state.autonomy.clear();
            state.plan.clear();
            if (mode == ControlMode::Explore) std::printf("[inspection] started\n");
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

        const auto snapshot = state.map.snapshot();
        if (!snapshot || !snapshot->tracking ||
            !std::isfinite(snapshot->match_score) ||
            snapshot->match_score < options.slam.min_score ||
            net::Clock::now() - snapshot->stamp > std::chrono::milliseconds(500)) {
            // No recent accepted localisation: hold still until SLAM recovers.
            pacer.reset();
            state.plan.clear();
            state.autonomy.publish(stop());
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }

        if (mode == ControlMode::Return) {
            state.autonomy.publish(pacer.gate(net::Clock::now(),
                return_route.step(snapshot->pose, options.autonomy.speed), snapshot));
            state.plan.publish({!return_route.finished(), return_route.goal(), return_route.path()});
            if (return_route.finished()) {
                state.autonomy.publish(stop());
                state.plan.clear();
                releaseToOperator(state);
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
                releaseToOperator(state);
                net::sleepUntil(net::Clock::now() + kCycle, state.running);
                continue;
            }

            state.autonomy.publish(
                pacer.gate(net::Clock::now(), driver.step(*snapshot), snapshot));
            publishPlan(state, driver);
            if (driver.arrived() || driver.unreachable()) {
                // Nothing left to do with this target. Sitting in an autonomous
                // mode with no goal would leave the button on the operator
                // screen claiming the robot is driving itself.
                state.autonomy.publish(stop());
                state.plan.clear();
                releaseToOperator(state);
            }
            net::sleepUntil(net::Clock::now() + kCycle, state.running);
            continue;
        }

        if (!inspection_started) {
            inspection.start(snapshot->pose, net::Clock::now(), options.inspection_distance_m);
            inspection_started = true;
        }
        if (inspection.phase() == Inspection::Phase::Measure && measurement == 0) {
            state.measurement_ready_after_ns.store(0); // inspection already settled for a second
            state.measurement_deadline_ns.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
                net::Clock::now().time_since_epoch()).count() + 5000000000LL);
            measurement = state.measurement_requested.fetch_add(1) + 1;
            std::printf("[inspection] stationary light measurement requested\n");
        }
        const auto statuses = state.obstacles.statuses(std::chrono::milliseconds(options.lidar.max_age_ms));
        bool obstacle = false;
        for (const int s : {proto::SECTOR_FORWARD, proto::SECTOR_FORWARD_LEFT, proto::SECTOR_FORWARD_RIGHT})
            obstacle = obstacle || statuses[s] == proto::SectorStatus::Red;
        const auto wanted = inspection.step(snapshot->pose, net::Clock::now(), options.autonomy.speed,
            obstacle, measurement != 0 && state.measurement_completed.load() >= measurement);
        if (inspection.measurementFailed()) state.measurement_failed.store(measurement);
        state.autonomy.publish(pacer.gate(net::Clock::now(), wanted, snapshot));
        state.plan.publish({!inspection.finished(), inspection.origin(), {inspection.origin()}});
        if (inspection.finished()) {
            state.autonomy.publish(stop());
            state.plan.clear();
            releaseToOperator(state);
            std::printf("[inspection] returned to launch position\n");
        }

        net::sleepUntil(net::Clock::now() + kCycle, state.running);
    }

    state.autonomy.clear();
    state.plan.clear();
}
