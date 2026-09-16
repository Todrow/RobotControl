#include "control/auto/autonomy.h"

#include <chrono>
#include <cstdio>
#include <utility>

#include "control/auto/explore.h"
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
    Explorer explorer(options.autonomy, options.slam.min_score);
    GotoPoint driver(options.autonomy, options.slam.min_score);
    // The no-odometry crutch: short bursts of motion with a pause between them,
    // so the scans SLAM matches against were taken while the robot was still.
    // Applied to both autonomous modes -- they steer through the same
    // PathFollower and smear the map in exactly the same way. Delete this and
    // its three uses below to get continuous driving back.
    StopAndScan pacer;

    ControlMode previous = ControlMode::Manual;
    bool announced_finish = false;

    while (state.running.load()) {
        const ControlMode mode = state.mode.load();

        if (mode != previous) {
            // Every mode change starts from a clean plan. Resuming a route built
            // before the operator took the stick would drive the robot from
            // wherever they left it back along a path that made sense somewhere
            // else.
            explorer.reset();
            driver.reset();
            pacer.reset();
            state.autonomy.clear();
            state.plan.clear();
            announced_finish = false;
            if (mode == ControlMode::Explore) std::printf("[explore] started\n");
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
        if (!snapshot) {
            // No map yet: SLAM has not seen its first scan.
            state.autonomy.publish(stop());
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

        // The goal deadline is wall-clock, and most of that clock is now spent
        // standing still; without this the explorer would abandon goals it was
        // making perfectly good progress towards.
        explorer.setPausedTotal(pacer.pausedTotal());
        state.autonomy.publish(pacer.gate(net::Clock::now(), explorer.step(*snapshot), snapshot));
        publishPlan(state, explorer);
        if (explorer.finished() && !announced_finish) {
            std::printf("[explore] no reachable frontier left; area mapped\n");
            announced_finish = true;
        } else if (!explorer.finished()) {
            announced_finish = false;
        }

        net::sleepUntil(net::Clock::now() + kCycle, state.running);
    }

    state.autonomy.clear();
    state.plan.clear();
}
