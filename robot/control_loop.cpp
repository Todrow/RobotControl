// socket_utils.h first: on Windows it has to pull in winsock2.h ahead of
// anything that could reach windows.h.
#include "systems/rpi/link/socket_utils.h"
#include "tuning.h"

#include "control_loop.h"

#include <algorithm>
#include <cstdio>
#include <optional>

#include "control/manual/teleop.h"
#include "control/safety/drive_gate.h"
#include "control/safety/motion_clearance.h"
#include "supervisor/intents.h"
#include "systems/rpi/drive/drive_controller.h"
#include "systems/rpi/link/command_link.h"
#include "systems/rpi/servos/servo_controller.h"

namespace {

// How long the loop may sit in accept() before looking at the clock again.
constexpr auto kAcceptPoll = std::chrono::milliseconds(tuning::control::accept_poll_ms);
// Shorter while driving itself: with no operator connected this is also how
// often the ESP32 gets fed, and it stops the motors after 500 ms of silence.
// It is also the resolution at which a stop-and-scan burst can be delivered
// with nobody connected -- a burst of motion is 50 ms, and sampling the
// autonomy slot at the same period could miss one entirely or stretch it to
// double. With a controller attached the inner loop already applies commands
// every COMMAND_PERIOD_MS, so this only governs the unattended case.
constexpr auto kAutonomousPoll = std::chrono::milliseconds(tuning::control::autonomous_poll_ms);
// A controller that goes quiet this long has lost the link. Far above
// proto::COMMAND_PERIOD_MS, so ordinary scheduling jitter never trips it.
constexpr auto kReceiveTimeout = std::chrono::milliseconds(tuning::control::receive_timeout_ms);
constexpr auto kManualMaxAge = std::chrono::milliseconds(tuning::control::manual_max_age_ms);
constexpr auto kVideoGrace = std::chrono::seconds(tuning::control::video_grace_s);
// An autonomy command older than this reads as STOP: the explorer thread has
// stalled, and a robot must not keep driving on a command nobody is refreshing.
constexpr auto kAutonomyMaxAge = std::chrono::milliseconds(tuning::control::autonomy_max_age_ms);

// Manual and autonomous commands use the same brake before reaching the drive.
proto::DriveCommand gated(const proto::DriveCommand& command, const RobotOptions& options,
                          RobotState& state) {
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        net::Clock::now().time_since_epoch()).count();
    if (now_ns < state.measurement_hold_until_ns.load()) return {proto::Direction::STOP, 0};
    if (options.lidar.enforce)
        state.obstacles.forCommand(command, options.lidar.zone,
                                   std::chrono::milliseconds(options.lidar.max_age_ms));
    const auto verdict = motionClearance(state, options.lidar, command);
    if (verdict == DriveClearance::Clear) return command;
    using Direction = proto::Direction;
    const bool can_slow = command.direction == Direction::FORWARD || command.direction == Direction::BACKWARD ||
                          command.direction == Direction::LEFT || command.direction == Direction::RIGHT;
    if (verdict == DriveClearance::Blocked && can_slow && command.speed > options.autonomy.speed) {
        const proto::DriveCommand slow{command.direction, options.autonomy.speed};
        if (motionClearance(state, options.lidar, slow) == DriveClearance::Clear) return slow;
    }
    return {proto::Direction::STOP, 0};
}

void publishSensors(DriveController& drive, RobotState& state) {
    const auto telemetry = drive.readTelemetry();
    const auto last_motion = imu::Clock::time_point(std::chrono::duration_cast<imu::Clock::duration>(
        std::chrono::nanoseconds(state.last_drive_motion_ns.load())));
    const auto received = imu::Clock::now();
    if (!telemetry.imu_samples.empty()) {
        state.imu.publish(telemetry.imu_samples, received, last_motion, tuning::imu::magnetic_reference_ut);
    } else if (telemetry.fused_heading_centideg) {
        state.imu.publishFused(*telemetry.fused_heading_centideg, received);
    }
    if (telemetry.has_light)
        state.publishLightSample(telemetry.light_raw, telemetry.light_mv);
    if (telemetry.sonar_mm > 0) state.publishSonarMm(telemetry.sonar_mm);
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
    if (wanted == ControlMode::Explore) {
        const auto snapshot = state.map.snapshot();
        const auto now = net::Clock::now();
        const auto last_motion = net::Clock::time_point(std::chrono::duration_cast<net::Clock::duration>(
            std::chrono::nanoseconds(state.last_drive_motion_ns.load())));
        if (!state.command_link_up.load() || !snapshot || !snapshot->tracking ||
            now - snapshot->stamp > std::chrono::milliseconds(tuning::autonomy::pose_max_age_ms)) {
            if (state.mode.load() == ControlMode::Manual) {
                auto expected = ControlMode::Explore;
                state.mode_requested.compare_exchange_strong(expected, ControlMode::Manual);
                std::printf("[inspection] start declined: command link or localization unavailable\n");
            }
            return;
        }
        if (now - last_motion < std::chrono::milliseconds(tuning::inspection::start_settle_ms))
            return;
    }
    state.autonomy.clear();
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
    std::optional<net::Deadline> video_until;
    bool require_neutral = false;

    while (state.running.load()) {
        applyModeRequest(state);
        const bool autonomous = state.mode.load() != ControlMode::Manual;
        if (autonomous && video_until) *video_until = net::Clock::now() + kVideoGrace;
        if (video_until && net::Clock::now() >= *video_until) {
            video_target.clearPeer();
            video_until.reset();
        }

        // Wake up for whichever comes first: a controller, or the next thing the
        // robot has to do on its own. Reconnecting has to stay possible
        // throughout the link-loss manoeuvre and throughout autonomous driving.
        const auto accept_poll = autonomous || options.drive_uart.imu_telemetry ?
            kAutonomousPoll : kAcceptPoll;
        auto accept_deadline = net::Clock::now() + accept_poll;
        const auto accepted = link.waitForClient(accept_deadline, state.running);

        if (accepted == net::IoResult::Timeout) {
            if (!state.running.load()) break;
            const auto requested = autonomous ? state.autonomy.command(kAutonomyMaxAge) :
                proto::DriveCommand{proto::Direction::STOP, 0.0f};
            const auto allowed = gated(requested, options, state);
            recordAllowed(state, allowed);
            if (!drive.apply(allowed)) {
                state.abort();
                break;
            }
            publishSensors(drive, state);
            continue;
        }
        if (accepted == net::IoResult::Stopped) break;
        if (accepted != net::IoResult::Ok) {
            std::fprintf(stderr, "[cmd] accept failed (socket error %d)\n", net::lastError());
            state.abort();
            break;
        }

        video_until.reset();
        video_target.setPeer(link.peer());
        std::printf("[cmd] control connected: %s\n", link.peer().c_str());

        teleop.reset();
        bool connection_lost = false;
        bool gate_blocking = false;
        bool session_motion = false;
        bool end_requested = false;
        proto::DriveCommand last_manual{proto::Direction::STOP, 0.0f};
        auto last_service = net::Clock::now();
        auto last_frame = last_service;
        const auto service_safety = [&] {
            const auto now = net::Clock::now();
            if (now - last_service < kAutonomousPoll) return;
            last_service = now;
            const auto before = state.mode.load();
            applyModeRequest(state);
            if (before != state.mode.load()) last_manual = {proto::Direction::STOP, 0.0f};
            // Stop advancing on stale manual input before the link-loss timer.
            const bool fresh_manual = now - last_frame < kManualMaxAge &&
                state.mode_requested.load() == ControlMode::Manual;
            const auto requested = state.mode.load() != ControlMode::Manual ?
                state.autonomy.command(kAutonomyMaxAge) :
                fresh_manual ? last_manual : proto::DriveCommand{proto::Direction::STOP, 0.0f};
            const auto allowed = gated(requested, options, state);
            recordAllowed(state, allowed);
            if (!drive.apply(allowed)) state.abort();
            publishSensors(drive, state);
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
            if (frame.drive_cmd.direction == proto::END_SESSION && frame.drive_cmd.speed == 0) {
                end_requested = true;
                require_neutral = true;
                state.command_link_up.store(false);
                state.mode_requested.store(ControlMode::Manual);
                state.mode.store(ControlMode::Manual);
                state.autonomy.clear();
                state.goal_request.clear();
                break;
            }
            if (!validDesiredState(frame)) {
                std::fprintf(stderr, "[cmd] invalid command; closing connection\n");
                break;
            }
            last_frame = net::Clock::now();
            state.command_link_up.store(true);
            // A complete valid command proves the link is back. Return stops
            // immediately even if the operator is sending neutral commands.
            if (state.mode.load() == ControlMode::Return ||
                state.mode_requested.load() == ControlMode::Return) {
                require_neutral = true;
                state.mode_requested.store(ControlMode::Manual);
                state.mode.store(ControlMode::Manual);
                state.autonomy.clear();
            }
            OperatorIntent intent = intentFrom(frame);
            if (require_neutral) {
                if (intent.drive.direction == proto::Direction::STOP) require_neutral = false;
                intent.drive = {proto::Direction::STOP, 0.0f};
            }
            last_manual = teleop.drive(intent);
            operatorTookOver(intent, state);
            if (last_manual.direction != proto::Direction::STOP && last_manual.speed > 0) {
                auto pending = ControlMode::Explore;
                if (state.mode.load() == ControlMode::Manual)
                    state.mode_requested.compare_exchange_strong(pending, ControlMode::Manual);
            }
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

            const proto::DriveCommand requested = driving_itself ? state.autonomy.command(kAutonomyMaxAge) :
                state.mode_requested.load() == ControlMode::Explore ?
                    proto::DriveCommand{proto::Direction::STOP, 0.0f} : last_manual;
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
            if (allowed.direction != proto::Direction::STOP && allowed.speed > 0.0f)
                session_motion = true;
            publishSensors(drive, state);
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
        if (end_requested && drive_stopped) link.acknowledgeStop(state.running);
        if (connection_lost && (session_motion || state.mode.load() != ControlMode::Manual))
            require_neutral = true;
        // Keep video aimed at the operator while an offline mission is active.
        if (!drive_stopped || !servos.release()) state.abort();
        if (connection_lost && state.mode.load() != ControlMode::Return) {
            const bool retrace = (session_motion || state.mode.load() != ControlMode::Manual) &&
                                 state.return_available.load() && state.running.load();
            state.autonomy.clear();
            state.mode_requested.store(retrace ? ControlMode::Return : ControlMode::Manual);
            if (retrace) std::printf("[cmd] link lost; stopped, requesting recorded-route return\n");
        }
        if (state.mode.load() == ControlMode::Manual && state.mode_requested.load() == ControlMode::Manual) {
            video_target.clearPeer();
        } else {
            video_until = net::Clock::now() + kVideoGrace;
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
