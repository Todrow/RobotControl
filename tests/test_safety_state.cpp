#include <cstdio>

#include "control/safety/motion_clearance.h"
#include "control/safety/pivot_clearance.h"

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

    RobotState chassis;
    LidarOptions lidar;
    lidar.enforce = true;
    const LidarDistances corridor_ranges{1200, 40, 40, 1200, 40, 40};
    const LidarDistances swept_circle_ranges{1200, 5, 5, 1200, 5, 5};
    LaserScan corridor;
    corridor.points = {{0.02f, 0.155f}, {0.02f, -0.155f}, {1.2f, 0.0f}};
    chassis.obstacles.update(corridor_ranges, zone, 0, proto::Direction::STOP, now, &swept_circle_ranges, &corridor);
    check(motionClearance(chassis, lidar, forward) == DriveClearance::Clear,
          "side walls outside the swept front do not block straight driving");
    check(motionClearance(chassis, lidar, {proto::Direction::LEFT, .31f}) == DriveClearance::Blocked,
          "those walls can still block a pivot");
    corridor.points.push_back({0.13f, 0.0f});
    chassis.obstacles.update(corridor_ranges, zone, 0, proto::Direction::STOP, now, &swept_circle_ranges, &corridor);
    check(motionClearance(chassis, lidar, {proto::Direction::FORWARD, .31f}) == DriveClearance::Blocked,
          "an obstacle in the driving strip blocks crawling too");
    corridor.points.pop_back();
    chassis.obstacles.update(corridor_ranges, zone, 0, proto::Direction::STOP, now, &swept_circle_ranges, &corridor);
    chassis.publishSonarMm(kSonarStopMm);
    check(motionClearance(chassis, lidar, forward) == DriveClearance::Blocked,
          "fresh ultrasound blocks movement toward a close obstacle");
    check(motionClearance(chassis, lidar, {proto::Direction::BACKWARD, .31f}) == DriveClearance::Clear,
          "the front ultrasonic sensor does not prevent reversing away");

    ObstacleState approaching;
    const proto::DriveCommand crawl{proto::Direction::FORWARD, .31f};
    approaching.update(corridor_ranges, zone, 0, proto::Direction::STOP,
                       now - std::chrono::milliseconds(100), nullptr, &corridor);
    corridor.points.back().x = .45f;
    approaching.update(corridor_ranges, zone, 0, proto::Direction::STOP, now, nullptr, &corridor);
    check(approaching.clearance(crawl, zone, age, 0, now) == DriveClearance::Blocked,
          "a fast approach in the driving strip increases the braking allowance");

    const RobotFootprint sim_hull{.114f, .114f, .114f};
    LaserScan corner;
    corner.points = {{.133f, .085f}};
    check(!pivotBlocked(corner, sim_hull, 0, .23f, 12),
          "the robot may turn the corner away from a nearby wall");
    check(pivotBlocked(corner, sim_hull, 0, -.23f, 12),
          "the opposite turn would sweep a corner into the wall");
    corner.points = {{.20f, 0}};
    check(!pivotBlocked(corner, sim_hull, 0, 3.1416f, 12),
          "the robot can pivot at a wall that blocks forward travel");

    ObstacleState adjustable;
    BrakingZone adjusted_zone;
    adjusted_zone.red_base_mm = 40;
    RobotFootprint hull;
    LaserScan wall;
    wall.points = {{hull.front_m + .060f, 0}};
    const proto::DriveCommand creep{proto::Direction::FORWARD, .01f};
    const proto::DriveCommand pivot{proto::Direction::LEFT, .01f};
    const LidarDistances ring{30, 30, 30, 30, 30, 30};
    for (uint16_t percent : {100, 200, 50}) {
        adjustable.setClearancePercent(percent);
        adjustable.update(corridor_ranges, adjusted_zone, 0, proto::Direction::STOP,
                          now, &ring, &wall, hull);
        const auto expected = percent == 200 ? DriveClearance::Blocked : DriveClearance::Clear;
        check(adjustable.clearance(creep, adjusted_zone, age, 0, now) == expected,
              "base clearance changes the forward stop distance");
        check(adjustable.clearance(pivot, adjusted_zone, age, 0, now) == expected,
              "pivot clearance scales with the same coefficient");
    }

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
