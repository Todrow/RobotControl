#include "control/auto/stop_and_scan.h"

namespace {

proto::DriveCommand stop() noexcept { return {proto::Direction::STOP, 0.0f}; }

// Turning in place is the expensive motion -- it sweeps the whole scan across
// the room without translating anywhere -- so it gets the short burst.
// Everything that carries the hull forward or back, arcs included, gets the
// long one.
bool turnsInPlace(proto::Direction direction) noexcept {
    return direction == proto::Direction::LEFT || direction == proto::Direction::RIGHT;
}

}  // namespace

StopAndScan::Clock::duration StopAndScan::budgetFor(proto::Direction direction) const noexcept {
    return turnsInPlace(direction) ? kTurnPulse : kDrivePulse;
}

void StopAndScan::reset() noexcept {
    phase_ = Phase::Driving;
    phase_started_ = {};
    pulse_open_ = false;
    settle_from_ = nullptr;
    scans_seen_ = 0;
    paused_total_ = std::chrono::milliseconds(0);
}

proto::DriveCommand StopAndScan::gate(Clock::time_point now, const proto::DriveCommand& wanted,
                                      const std::shared_ptr<const MapSnapshot>& snapshot) {
    if (!kStopAndScan) return wanted;

    if (phase_ == Phase::Settling) {
        // Count the revolutions SLAM accepted while the robot stood here. A
        // different pointer is a scan that matched and went into the map; the
        // same one means SLAM has produced nothing new yet.
        if (snapshot && snapshot.get() != settle_from_) {
            settle_from_ = snapshot.get();
            ++scans_seen_;
        }
        const auto elapsed = now - phase_started_;
        const bool collected = scans_seen_ >= kCleanScans && elapsed >= kMinSettle;
        if (!collected && elapsed < kMaxSettle) return stop();

        paused_total_ += std::chrono::duration_cast<std::chrono::milliseconds>(elapsed);
        phase_ = Phase::Driving;
        pulse_open_ = false;
    }

    // A planner STOP is not a burst: nothing is moving, so nothing is smearing,
    // and there is nothing to pause for. Close the burst so the next real
    // command starts with a whole one rather than with the remains of one that
    // expired while the robot stood still.
    if (wanted.direction == proto::Direction::STOP || wanted.speed <= 0.0f) {
        pulse_open_ = false;
        return wanted;
    }

    if (!pulse_open_) {
        pulse_open_ = true;
        phase_started_ = now;
        return wanted;
    }

    if (now - phase_started_ < budgetFor(wanted.direction)) return wanted;

    // Burst spent. Stand still and collect clean revolutions.
    phase_ = Phase::Settling;
    phase_started_ = now;
    pulse_open_ = false;
    settle_from_ = snapshot ? snapshot.get() : nullptr;
    scans_seen_ = 0;
    return stop();
}
