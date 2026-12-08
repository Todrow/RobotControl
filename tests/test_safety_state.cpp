#include "state.h"
#include <cstdio>

int main() {
    int failures = 0;
    const auto check = [&](bool ok, const char* msg) {
        if (!ok) { std::fprintf(stderr, "%s\n", msg); ++failures; }
    };
    ObstacleState state;
    BrakingZone zone;
    const auto age = std::chrono::milliseconds(250);
    const proto::DriveCommand forward{proto::Direction::FORWARD, 1.0f};
    check(motionForbidden(forward.direction, state.forCommand(forward, zone, age)),
          "startup blocks drive without a scan");
    const LidarDistances distances{350, 1500, 1500, 1500, 1500, 1500};
    state.update(distances, zone, 0, proto::Direction::STOP);
    check(motionForbidden(forward.direction, state.forCommand(forward, zone, age)),
          "requested full speed includes stopping distance before motors start");
    check(motionForbidden(forward.direction, state.forCommand(forward, zone, age)),
          "a blocked command cannot clear its own braking threshold");
    check(!motionForbidden(proto::Direction::BACKWARD,
          state.forCommand({proto::Direction::BACKWARD, .3f}, zone, age)), "reverse escape stays available");
    state.update(distances, zone, 0, proto::Direction::STOP,
                 std::chrono::steady_clock::now() - std::chrono::seconds(1));
    check(motionForbidden(forward.direction, state.forCommand(forward, zone, age)),
          "old acquisition timestamp cannot look fresh after publication");
    ObstacleState turning;
    const auto now = std::chrono::steady_clock::now();
    const LidarDistances first{500, 300, 500, 500, 500, 500};
    const LidarDistances second{300, 500, 500, 500, 500, 500};
    turning.update(first, zone, 0, proto::Direction::STOP, now-std::chrono::milliseconds(50), &first);
    turning.update(second, zone, 0, proto::Direction::STOP, now, &second);
    check(!motionForbidden(proto::Direction::LEFT,
        turning.forCommand({proto::Direction::LEFT, .31f}, zone, age)),
        "a static obstacle crossing sector boundaries must not invent closing speed during a pivot");
    RobotState measurement;
    measurement.measurement_requested.store(1);
    measurement.measurement_ready_after_ns.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
        (now+std::chrono::seconds(1)).time_since_epoch()).count());
    measurement.publishLightSample(1000, 1100);
    check(measurement.measurement_completed.load() == 0, "a sample before stationary settling cannot complete a measurement");
    measurement.measurement_ready_after_ns.store(0);
    measurement.publishLightSample(1000, 1100);
    check(measurement.measurement_completed.load() == 1, "fresh stationary sample completes measurement");
    measurement.measurement_requested.store(2);
    measurement.measurement_failed.store(2);
    measurement.publishLightSample(1000, 1100);
    check(measurement.measurement_completed.load() == 1, "late data cannot resurrect a failed stationary measurement");
    return failures ? 1 : 0;
}
