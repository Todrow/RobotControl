#include "control/auto/return_route.h"
#include "control/auto/inspection.h"
#include "systems/esp32/light_telemetry.h"
#include "systems/rpi/link/video_quality.h"
#include "control/safety/footprint.h"
#include <cstdio>

int main() {
    int failures = 0;
    const auto check = [&](bool c, const char* m) { if (!c) { std::puts(m); ++failures; } };
    RobotFootprint hull;
    check(std::fabs(hull.clearanceMm(.165f, 0)-100) < .01f, "front clearance uses measured 65 mm");
    check(std::fabs(hull.clearanceMm(-.230f, 0)-100) < .01f, "rear clearance uses measured 130 mm");
    check(std::fabs(hull.clearanceMm(0, .215f)-100) < .01f, "side clearance uses measured 115 mm");
    check(hull.clearanceMm(.165f, .215f) > 140, "corner clearance is Euclidean");
    int raw = 0, mv = 0;
    check(parseLightTelemetry("LIGHT:2048|MV:1250", raw, mv) && raw == 2048 && mv == 1250,
          "actual ESP32 light telemetry parsed");
    for (auto bad : {"LIGHT:-1|MV:0", "LIGHT:4096|MV:0", "LIGHT:20|MV:5000", "LIGHT:20|MV:4junk", "G:0"})
        check(!parseLightTelemetry(bad, raw, mv), "malformed light reading rejected");
    ReturnRoute route;
    for (int i = 0; i < 6; ++i) route.observe({i * .1f, 0, 0});
    route.start();
    check(route.step({.5f, 0, 0}, .31f).direction == proto::Direction::BACKWARD,
          "link return retraces a forward journey in reverse without an unnecessary U-turn");
    for (int i = 4; i >= 0; --i) route.step({i * .1f, 0, 0}, .31f);
    check(route.finished(), "recorded route finishes at the original connected position");
    auto now = Inspection::Clock::now();
    Inspection mission;
    mission.start({}, now, .5f);
    check(mission.step({}, now, .31f, false, false).direction == proto::Direction::FORWARD, "inspection starts forward");
    const Pose2D far{.5f, 0, 0};
    check(mission.step(far, now, .31f, false, false).direction == proto::Direction::STOP, "50 cm triggers stop");
    mission.step(far, now + std::chrono::seconds(1), .31f, false, false);
    check(mission.phase() == Inspection::Phase::Measure, "measurement waits until stationary");
    check(mission.step(far, now + std::chrono::seconds(5), .31f, false, false).direction == proto::Direction::STOP,
          "no sensor reading means no fabricated measurement or premature return");
    mission.step(far, now + std::chrono::seconds(6), .31f, false, true);
    check(mission.step(far, now + std::chrono::seconds(6), .31f, false, true).direction == proto::Direction::LEFT,
          "after measurement inspection turns around");
    check(mission.step({.5f, 0, 3.14159265f}, now, .31f, false, true).direction == proto::Direction::FORWARD,
          "inspection returns facing the launch point");
    mission.step({0, 0, 3.14159265f}, now, .31f, false, true);
    check(mission.finished(), "inspection completes at launch position");
    VideoQualityPolicy quality;
    check(quality.observe(300, false, now) == 2, "congestion immediately reduces video quality");
    check(quality.observe(1, false, now + std::chrono::seconds(3)) == 2, "quality recovery has hysteresis");
    check(quality.observe(1, false, now + std::chrono::seconds(11)) == 1, "quality gradually recovers");
    return failures ? 1 : 0;
}
