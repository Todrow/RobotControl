#include "systems/rpi/lidar/rotation_compensation.h"

#include <cstdio>

namespace {
using namespace std::chrono_literals;
const auto start = imu::Clock::time_point{} + 10s;
int failures = 0;
void check(bool result, const char* message) {
    if (result) return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++failures;
}

imu::Sample rotating(uint32_t time, int32_t rate = 90000) {
    imu::Sample sample;
    sample.millis = time;
    sample.gyro_mdps = rate;
    return sample;
}
}

int main() {
    imu::Sample sample;
    check(imu::parseLine("IMU:4294967295,-90000,30000,-40000,0\r", sample),
          "full sample including signed axes and a 32-bit uptime");
    check(sample.millis == UINT32_MAX && sample.gyro_mdps == -90000 &&
          sample.has_magnetic_field && sample.magnetic.y == -40000, "correct units and fields");
    char line[80];
    const size_t count = imu::formatLine(line, sizeof line, sample);
    imu::Sample roundtrip;
    check(count && imu::parseLine({line, count - 1}, roundtrip) &&
          roundtrip.millis == sample.millis && roundtrip.magnetic.y == sample.magnetic.y,
          "Arduino encoder can be decoded on the Pi");
    for (const auto* bad : {"IMU:4294967296,0", "IMU:1,90junk", "IMU:1,0,50000,0",
                            "IMU:1,0,50000,0,0,0", "IMU:1,3000000", "LIGHT:100|MV:700"}) {
        check(!imu::parseLine(bad, sample), "malformed and unrelated packets are rejected");
    }

    imu::Orientation orientation;
    orientation.publish({rotating(UINT32_MAX-59), rotating(0)}, start+60ms, start, 0);
    orientation.publish({rotating(60)}, start+120ms, start, 0);
    const auto history = orientation.recent(start+120ms);
    const auto mid = imu::headingAt(history, start+30ms);
    const auto first = imu::headingAt(history, start);
    const auto last = imu::headingAt(history, start+120ms);
    check(history.size() == 3 && first && last && first->segment == last->segment,
          "uint32 uptime wraps without restarting the orientation");
    check(mid && std::abs(mid->radians - 2.7*imu::kPi/180) < 1e-6,
          "heading is interpolated at beam time using acquisition intervals");

    LaserScan scan;
    if (first && last) {
        scan.points.push_back({2, 0, start});
        scan.points.push_back({static_cast<float>(2*std::cos(last->radians)),
                               static_cast<float>(-2*std::sin(last->radians)), start+120ms});
        LaserScan safety = scan;
        appendRotatedSafetyHits(safety, history);
        check(safety.size() == 3 && safety.points.front().y == 0 &&
              std::abs(safety.points.back().y - scan.points[1].y) < 1e-5,
              "safety keeps raw hits and checks the same wall in the latest chassis frame");
        check(compensateScanRotation(scan, history, *first), "whole scan has IMU coverage");
        check(std::abs(scan.points[1].x - 2) < 1e-5 && std::abs(scan.points[1].y) < 1e-5,
              "rotating chassis still sees the same wall in the first ray's frame");
        scan.points.push_back({1, 1, start+121ms});
        check(!compensateScanRotation(scan, history, *first) && scan.points[2].x == 1,
              "missing coverage leaves raw points alone");
    }
    check(orientation.recent(start+321ms).empty(), "disconnected IMU ages out");
    orientation.publish({rotating(5), rotating(25)}, start+420ms, start, 0);
    const auto restarted = orientation.recent(start+420ms);
    const auto after = imu::headingAt(restarted, start+420ms);
    check(first && after && first->segment != after->segment &&
          !imu::headingAt(restarted, start+300ms), "reboot breaks measurement continuity");

    check(orientation.rotationSince(after, start+420ms) == 0 &&
          orientation.rotationSince(first, start+420ms) == 0,
          "no steering correction across an IMU reset");
    imu::Orientation live;
    live.publishFused(0, start);
    const auto anchor = live.recent(start).back();
    live.publishFused(900, start+20ms);
    check(std::abs(live.rotationSince(anchor, start+25ms) - 9*imu::kPi/180) < 1e-6 &&
          live.rotationSince(anchor, start+500ms) == 0, "fresh steering delta ages out");

    // Same simulated gyro bias in both cases. A calibrated stationary field
    // can reduce drift, while a disturbed field must give the gyro-only result.
    imu::Orientation gyro, fused, disturbed;
    for (uint32_t t = 0; t <= 4000; t += 20) {
        auto s = rotating(t, 2000);
        s.has_magnetic_field = true;
        s.magnetic = {50000, 0, 0};
        const auto now = start + std::chrono::milliseconds(t);
        gyro.publish({s}, now, now, 0);
        fused.publish({s}, now, now, 50);
        s.magnetic = t < 20 ? imu::MagneticField{50000, 0, 0}
                 : t < 2000 ? imu::MagneticField{90000, 0, 0}
                            : imu::MagneticField{0, 50000, 0};
        disturbed.publish({s}, now, now, 50);
    }
    const auto pure = gyro.recent(start+4s).back().radians;
    const auto corrected = fused.recent(start+4s).back().radians;
    check(corrected > 0 && corrected < pure * .75, "valid field corrects drift gradually");
    check(std::abs(disturbed.recent(start+4s).back().radians - pure) < 1e-6,
          "both abnormal magnitude and a same-strength angle spike are discarded");

    imu::Orientation still;
    for (uint32_t t = 0; t <= 12000; t += 20)
        still.publish({rotating(t, 1000)}, start + std::chrono::milliseconds(t), start-2s, 0);
    check(still.recent(start+12s).back().radians < 3*imu::kPi/180,
          "gyro zero bias is learned at rest");

    return failures ? 1 : 0;
}
