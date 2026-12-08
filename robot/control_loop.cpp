// socket_utils.h first: on Windows it has to pull in winsock2.h ahead of
// anything that could reach windows.h.
#include "systems/rpi/link/socket_utils.h"

#include "control_loop.h"

#include <algorithm>
#include <cstdio>

#include "control/manual/teleop.h"
#include "control/safety/drive_gate.h"
#include "supervisor/intents.h"
#include "systems/rpi/drive/drive_controller.h"
#include "systems/rpi/link/command_link.h"
#include "systems/rpi/servos/servo_controller.h"

namespace {

// How long the loop may sit in accept() before looking at the clock again.
constexpr auto kAcceptPoll = std::chrono::milliseconds(200);
// Shorter while driving itself: with no operator connected this is also how
// often the ESP32 gets fed, and it stops the motors after 500 ms of silence.
// It is also the resolution at which a stop-and-scan burst can be delivered
// with nobody connected -- a burst of motion is 50 ms, and sampling the
// autonomy slot at the same period could miss one entirely or stretch it to
// double. With a controller attached the inner loop already applies commands
// every COMMAND_PERIOD_MS, so this only governs the unattended case.
constexpr auto kAutonomousPoll = std::chrono::milliseconds(20);
// A controller that goes quiet this long has lost the link. Far above
// proto::COMMAND_PERIOD_MS, so ordinary scheduling jitter never trips it.
constexpr auto kReceiveTimeout = std::chrono::milliseconds(500);
// An autonomy command older than this reads as STOP: the explorer thread has
// stalled, and a robot must not keep driving on a command nobody is refreshing.
constexpr auto kAutonomyMaxAge = std::chrono::milliseconds(400);

// The safety gate, applied to every command regardless of where it came from --
// operator, link-loss manoeuvre or autonomy. Reads the verdict the lidar module
// published -- never a second copy of the thresholds -- with the same staleness
// cutoff telemetry uses, so a sector going Red (or its sample ageing out) takes
// effect within one pass.
proto::DriveCommand gated(const proto::DriveCommand& command, const RobotOptions& options,
                          RobotState& state) {
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        net::Clock::now().time_since_epoch()).count();
    if (now_ns < state.measurement_hold_until_ns.load()) return {proto::Direction::STOP, 0};
    if (!options.lidar.enforce) return command;
    const SectorStatuses sectors =
        state.obstacles.forCommand(command, options.lidar.zone,
                                   std::chrono::milliseconds(options.lidar.max_age_ms));
    return gateDriveCommand(command, sectors);
}

// Picks up whatever gyro heading the ESP32 has reported since the last call
// and hands it to the blackboard for SLAM. Best-effort and cheap either way:
// no telemetry yet, or none since last time, just leaves state.imu as it was.
void publishImu(DriveController& drive, RobotState& state) {
    float yaw_heading_deg = 0.0f;
    if (drive.takeYawHeadingDeg(yaw_heading_deg)) state.imu.publish(yaw_heading_deg);
    int raw = 0, mv = 0;
    if (drive.takeLightSample(raw, mv)) {
        state.publishLightSample(raw, mv);
    }
}

// Record what the drive was actually allowed to run. The lidar thread reads this
// to floor the braking zone, and it has to be the gated command: a floor fed
// from what was merely requested keeps claiming closing motion that the gate is
// preventing, which is how a robot ends up permanently forbidden to move.
void recordAllowed(RobotState& state, const proto::DriveCommand& allowed) {
    if (allowed.direction != proto::Direction::STOP && allowed.speed > 0.0f)
        state.last_drive_motion_ns.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
            net::Clock::now().time_since_epoch()).count());
    state.drive_speed.store(allowed.direction == proto::Direction::STOP ? 0.0f : allowed.speed);
    state.drive_direction.store(allowed.direction);
}

const char* modeName(ControlMode mode) noexcept {
    switch (mode) {
        case ControlMode::Explore: return "EXPLORE";
        case ControlMode::Goto: return "GOTO";
        case ControlMode::Return: return "RETURN";
        case ControlMode::Manual: break;
    }
    return "MANUAL";
}

// Somebody asked for autonomy, or dropped it. Publishing the mode here, in the
// one thread that acts on it, keeps "who is driving" a single decision rather
// than a race between the button, the map and the planner.
void applyModeRequest(RobotState& state) {
    const ControlMode wanted = state.mode_requested.load();
    if (state.mode.load() == wanted) return;
    state.mode.store(wanted);
    std::printf("[cmd] mode: %s\n", modeName(wanted));
}

// Any real movement command from the operator takes the robot back. Grabbing the
// stick has to work instantly and without thinking -- that is the whole point of
// having a human in the loop -- so this cancels autonomy rather than asking it
// to stop politely. A STOP or a camera-only frame is not a grab: the controller
// sends those continuously whether or not anyone is touching the keys.
bool operatorTookOver(const OperatorIntent& intent, RobotState& state) {
    if (state.mode.load() == ControlMode::Manual) return false;
    if (intent.drive.direction == proto::Direction::STOP || intent.drive.speed <= 0.0f)
        return false;
    state.mode_requested.store(ControlMode::Manual);
    state.mode.store(ControlMode::Manual);
    std::printf("[cmd] mode: MANUAL (operator took over)\n");
    return true;
}

}  // namespace

void runControlLoop(const RobotOptions& options, RobotState& state, VideoTarget& video_target) {
    CommandLink link(options.command_port);
    if (!link.open()) {
        state.abort();
        return;
    }

    DriveController drive(options.drive_uart);
    ServoController servos(options.servos);
    if (!drive.initialize() || !servos.initialize()) {
        state.abort();
        return;
    }

    Teleop teleop;

    while (state.running.load()) {
        applyModeRequest(state);
        const bool autonomous = state.mode.load() != ControlMode::Manual;

        // Wake up for whichever comes first: a controller, or the next thing the
        // robot has to do on its own. Reconnecting has to stay possible
        // throughout the link-loss manoeuvre and throughout autonomous driving.
        auto accept_deadline = net::Clock::now() + (autonomous ? kAutonomousPoll : kAcceptPoll);
        const auto accepted = link.waitForClient(accept_deadline, state.running);

        if (accepted == net::IoResult::Timeout) {
            if (!state.running.load()) break;
            if (autonomous) {
                // Driving itself with nobody connected. Same gate, same UART,
                // same everything -- the only difference is where the command
                // came from.
                const proto::DriveCommand self = state.autonomy.command(kAutonomyMaxAge);
                const proto::DriveCommand allowed = gated(self, options, state);
                recordAllowed(state, allowed);
                if (!drive.apply(allowed)) {
                    state.abort();
                    break;
                }
                publishImu(drive, state);
            }
            continue;
        }
        if (accepted == net::IoResult::Stopped) break;
        if (accepted != net::IoResult::Ok) {
            std::fprintf(stderr, "[cmd] accept failed (socket error %d)\n", net::lastError());
            state.abort();
            break;
        }

        video_target.setPeer(link.peer());
        std::printf("[cmd] control connected: %s\n", link.peer().c_str());

        teleop.reset();
        bool connection_lost = false;
        bool gate_blocking = false;
        bool manual_motion = false;
        proto::DriveCommand last_manual{proto::Direction::STOP, 0.0f};
        auto last_service = net::Clock::now();
        const auto service_safety = [&] {
            const auto now = net::Clock::now();
            if (now - last_service < kAutonomousPoll) return;
            last_service = now;
            const auto before = state.mode.load();
            applyModeRequest(state);
            if (before != state.mode.load()) last_manual = {proto::Direction::STOP, 0.0f};
            const auto requested = state.mode.load() == ControlMode::Manual ? last_manual :
                state.autonomy.command(kAutonomyMaxAge);
            const auto allowed = gated(requested, options, state);
            recordAllowed(state, allowed);
            if (!drive.apply(allowed)) state.abort();
            publishImu(drive, state);
        };
        while (state.running.load()) {
            proto::DesiredState frame{};
            const auto received =
                link.receive(frame, net::Clock::now() + kReceiveTimeout, state.running,
                             service_safety);
            if (received != net::IoResult::Ok) {
                connection_lost = received == net::IoResult::Timeout ||
                                  received == net::IoResult::Closed ||
                                  received == net::IoResult::Error;
                if (received == net::IoResult::Timeout)
                    std::fprintf(stderr, "[cmd] no complete command within %lld ms\n",
                                 static_cast<long long>(kReceiveTimeout.count()));
                break;
            }
            if (!validDesiredState(frame)) {
                std::fprintf(stderr, "[cmd] invalid command; closing connection\n");
                break;
            }
            state.command_link_up.store(true);
            // A complete valid command proves the link is back. Return stops
            // immediately even if the operator is sending neutral commands.
            if (state.mode.load() == ControlMode::Return ||
                state.mode_requested.load() == ControlMode::Return) {
                state.mode_requested.store(ControlMode::Manual);
                state.mode.store(ControlMode::Manual);
                state.autonomy.clear();
            }
            const OperatorIntent intent = intentFrom(frame);
            last_manual = teleop.drive(intent);
            operatorTookOver(intent, state);
            applyModeRequest(state);
            const bool driving_itself = state.mode.load() != ControlMode::Manual;

            // The camera always follows the operator, in either mode: watching
            // where the robot is going is not the same as steering it.
            if (!servos.apply(teleop.camera(intent))) {
                state.clearAppliedCamera();
                state.abort();
                break;
            }
            if (options.servos.enabled) state.setAppliedCamera(teleop.camera(intent));

            const proto::DriveCommand requested =
                driving_itself ? state.autonomy.command(kAutonomyMaxAge) : teleop.drive(intent);
            const proto::DriveCommand allowed = gated(requested, options, state);
            // Record the actual actuator setpoint separately from the safety demand.
            recordAllowed(state, allowed);
            const bool blocked_now = allowed.direction != requested.direction;
            if (blocked_now != gate_blocking) {
                gate_blocking = blocked_now;
                if (blocked_now)
                    std::fprintf(stderr,
                                 "[cmd] obstacle gate: %s refused, obstacle or unknown sector; STOP\n",
                                 directionName(requested.direction));
                else
                    std::printf("[cmd] obstacle gate: path clear; operator control resumed\n");
            }
            // Forward every accepted command, including repeats, as a UART frame.
            if (!drive.apply(allowed)) {
                state.abort();
                break;
            }
            if (!driving_itself && allowed.direction != proto::Direction::STOP && allowed.speed > 0.0f)
                manual_motion = true;
            publishImu(drive, state);
            if (teleop.accept(intent) && !driving_itself) {
                const WheelPower wheels = driveWheelPower(requested);
                std::printf("[cmd] %s speed=%.2f  R:%d%%|L:%d%%  pitch=%+.3f yaw=%+.3f\n",
                            directionName(requested.direction), requested.speed,
                            wheels.right, wheels.left, intent.camera.pitch, intent.camera.yaw);
            }
        }

        state.command_link_up.store(false);
        state.clearAppliedCamera();
        recordAllowed(state, {proto::Direction::STOP, 0.0f});
        gated({proto::Direction::STOP, 0.0f}, options, state);
        const bool drive_stopped = drive.stop();
        video_target.clearPeer();
        if (!drive_stopped || !servos.release()) state.abort();
        // Manual driving and a one-off goal return on unexpected link loss.
        // Explore is an explicitly authorised offline mission (bounded above).
        if (connection_lost && state.mode.load() != ControlMode::Explore &&
            (manual_motion || state.mode.load() == ControlMode::Goto) &&
            state.return_available.load() && state.running.load()) {
            state.mode_requested.store(ControlMode::Return);
            state.autonomy.clear();
            std::printf("[cmd] link lost; stopped, requesting recorded-route return\n");
        }
        std::printf("[cmd] control disconnected: %s\n", link.peer().c_str());
        link.disconnect();
    }

    // Shutdown and I/O errors always release both outputs.
    state.clearAppliedCamera();
    recordAllowed(state, {proto::Direction::STOP, 0.0f});
    const bool drive_stopped = drive.stop();
    const bool servos_released = servos.release();
    if (!drive_stopped || !servos_released) state.abort();
    video_target.clearPeer();
}
