// Standalone stop-and-scan test: no robot, no lidar, no clock.
//   c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Icommon -Irobot
//       tests/test_stop_and_scan.cpp robot/control/auto/stop_and_scan.cpp
//       -o /tmp/t && /tmp/t
//
// The crutch exists to bound ONE quantity: how far the robot turns between two
// scans SLAM accepts. Everything checked here serves that -- that a pivot burst
// is the short one, that switching into a pivot mid-burst does not inherit the
// long straight-line budget, and that the pause waits for scans rather than for
// the clock. Time is passed in, so the whole file runs instantly.
#include "control/auto/stop_and_scan.h"

#include <cstdio>
#include <string>

namespace {

int failures = 0;

void check(bool condition, const std::string& what) {
    if (condition) return;
    std::fprintf(stderr, "FAIL: %s\n", what.c_str());
    ++failures;
}

using Clock = StopAndScan::Clock;
using Ms = std::chrono::milliseconds;

const proto::DriveCommand kForward{proto::Direction::FORWARD, 0.31f};
const proto::DriveCommand kPivot{proto::Direction::LEFT, 0.31f};
const proto::DriveCommand kStop{proto::Direction::STOP, 0.0f};

bool moving(const proto::DriveCommand& command) {
    return command.direction != proto::Direction::STOP;
}

// A distinct snapshot stands for one scan SLAM accepted; identity is all the
// pause looks at, so the contents never matter.
std::shared_ptr<const MapSnapshot> freshScan() {
    return std::make_shared<const MapSnapshot>();
}

// Runs the gate from `start` in `step` increments until it stops letting motion
// through, and returns how long the motion lasted. The same scan is served
// throughout, so no new revolution arrives during the burst.
Ms burstLength(StopAndScan& pacer, Clock::time_point start, const proto::DriveCommand& command,
               const std::shared_ptr<const MapSnapshot>& scan, Ms step = Ms(10)) {
    for (Ms elapsed{0}; elapsed <= Ms(2000); elapsed += step) {
        if (!moving(pacer.gate(start + elapsed, command, scan))) return elapsed;
    }
    return Ms(-1);
}

void testPivotBurstIsShort() {
    StopAndScan pacer(true);
    const auto scan = freshScan();
    const Ms length = burstLength(pacer, Clock::time_point{}, kPivot, scan);
    // The whole design rests on this number: at the 360-450 deg/s measured on
    // the robot, a burst this long is around 20 degrees of heading, against a
    // +-60 degree search window.
    check(length > Ms(0) && length <= StopAndScan::kTurnPulse + Ms(10),
          "a pivot burst is bounded by kTurnPulse, got " + std::to_string(length.count()) + " ms");
}

void testStraightBurstIsLonger() {
    StopAndScan pacer(true);
    const auto scan = freshScan();
    const Ms length = burstLength(pacer, Clock::time_point{}, kForward, scan);
    check(length > StopAndScan::kTurnPulse,
          "a straight burst outlasts a pivot burst, got " + std::to_string(length.count()) + " ms");
    check(length <= StopAndScan::kDrivePulse + Ms(10),
          "a straight burst is bounded by kDrivePulse, got " + std::to_string(length.count()) +
              " ms");
}

// The case that made the budget a per-cycle decision rather than something fixed
// when the burst opened: a burst that starts out driving forward and turns into
// a pivot must be cut at the pivot budget, not allowed to spend the far longer
// straight-line budget on rotation.
void testSwitchingIntoPivotCutsTheBurstShort() {
    StopAndScan pacer(true);
    const auto scan = freshScan();
    const Clock::time_point start{};

    // Drive forward past the pivot budget but well inside the straight one.
    const Ms driven = StopAndScan::kTurnPulse + Ms(60);
    check(driven < StopAndScan::kDrivePulse, "the test drives less than a full straight burst");
    for (Ms elapsed{0}; elapsed <= driven; elapsed += Ms(10))
        check(moving(pacer.gate(start + elapsed, kForward, scan)),
              "the forward burst is still running at " + std::to_string(elapsed.count()) + " ms");

    const proto::DriveCommand turned = pacer.gate(start + driven + Ms(10), kPivot, scan);
    check(!moving(turned), "switching to a pivot past kTurnPulse settles at once");
}

void testPauseWaitsForScansNotForTheClock() {
    StopAndScan pacer(true);
    auto scan = freshScan();
    const Clock::time_point start{};
    const Ms burst = burstLength(pacer, start, kPivot, scan);
    Clock::time_point now = start + burst;

    // Long past kMinSettle, but no new revolution has been accepted, so the
    // robot must still be standing. This is the point of counting scans: the
    // first scan after the wheels stop is still half smeared, and a pause
    // measured purely in milliseconds would drive off before a clean one landed.
    now += StopAndScan::kMinSettle + Ms(100);
    check(!moving(pacer.gate(now, kPivot, scan)), "with no new scans the pause holds");

    for (int i = 0; i < StopAndScan::kCleanScans; ++i) {
        scan = freshScan();
        now += Ms(100);  // one lidar period per accepted revolution
        pacer.gate(now, kPivot, scan);
    }
    check(moving(pacer.gate(now + Ms(10), kPivot, scan)),
          "the pause ends once kCleanScans revolutions have been accepted");
}

// SLAM rejecting every scan must not wedge the robot: with nothing accepted the
// counter never moves, so only the ceiling can end the pause.
void testPauseGivesUpAtTheCeiling() {
    StopAndScan pacer(true);
    const auto scan = freshScan();
    const Clock::time_point start{};
    const Ms burst = burstLength(pacer, start, kPivot, scan);
    const Clock::time_point settled = start + burst;

    check(!moving(pacer.gate(settled + StopAndScan::kMaxSettle - Ms(10), kPivot, scan)),
          "the pause holds right up to kMaxSettle");
    check(moving(pacer.gate(settled + StopAndScan::kMaxSettle + Ms(10), kPivot, scan)),
          "the pause gives up at kMaxSettle even with no scan accepted");
}

// A planner STOP is not a burst -- nothing is moving, so nothing is smearing --
// and standing still on the planner's orders must not eat the next burst.
void testPlannerStopDoesNotConsumeABurst() {
    StopAndScan pacer(true);
    const auto scan = freshScan();
    const Clock::time_point start{};

    for (Ms elapsed{0}; elapsed <= Ms(3000); elapsed += Ms(100))
        check(!moving(pacer.gate(start + elapsed, kStop, scan)), "a planner STOP passes through");

    const Ms length = burstLength(pacer, start + Ms(3100), kPivot, scan);
    check(length > Ms(0) && length <= StopAndScan::kTurnPulse + Ms(10),
          "a whole burst is available after a long planner STOP, got " +
              std::to_string(length.count()) + " ms");
}

// The explorer's goal deadline subtracts this, so it has to count the pauses and
// nothing else.
void testPausedTotalCountsOnlyPauses() {
    StopAndScan pacer(true);
    const auto scan = freshScan();
    const Clock::time_point start{};
    check(pacer.pausedTotal() == Ms(0), "nothing is paused before the first burst");

    const Ms burst = burstLength(pacer, start, kPivot, scan);
    check(pacer.pausedTotal() == Ms(0), "a burst on its own adds nothing to the paused total");

    pacer.gate(start + burst + StopAndScan::kMaxSettle + Ms(10), kPivot, scan);
    check(pacer.pausedTotal() >= StopAndScan::kMaxSettle,
          "the pause lands in the total, got " + std::to_string(pacer.pausedTotal().count()) +
              " ms");

    pacer.reset();
    check(pacer.pausedTotal() == Ms(0), "reset clears the paused total");
}

}  // namespace

int main() {
    StopAndScan continuous;
    const auto scan = freshScan();
    check(burstLength(continuous, Clock::time_point{}, kPivot, scan) == Ms(-1),
          "default configuration allows continuous pivoting");
    check(!moving(continuous.gate(Clock::now(), kStop, scan)), "STOP passes through");

    testPivotBurstIsShort();
    testStraightBurstIsLonger();
    testSwitchingIntoPivotCutsTheBurstShort();
    testPauseWaitsForScansNotForTheClock();
    testPauseGivesUpAtTheCeiling();
    testPlannerStopDoesNotConsumeABurst();
    testPausedTotalCountsOnlyPauses();

    if (failures != 0) {
        std::fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("Stop-and-scan tests passed\n");
    return 0;
}
