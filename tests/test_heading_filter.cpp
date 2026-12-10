#include "systems/esp32/motor_driver/heading_filter.h"
#include <cstdio>
#include <cstdlib>

using namespace robot_imu;
void check(bool ok, const char* message) {
    if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
Vec3 field(float heading) {
    return {.3f*std::cos(heading/kRadToDeg), -.3f*std::sin(heading/kRadToDeg), .35f};
}
int main() {
    HeadingFilter f;
    f.predict({0,0,0}, {0,0,1}, .02f);
    check(f.correct(field(170), .02f), "first compass establishes relative reference");
    check(f.heading == 0, "first compass must not snap heading to magnetic north");
    // Two full turns, crossing +/-180 and 360, with matching gyro and compass.
    for (int i = 1; i <= 2000; ++i) {
        f.predict({0,0,18}, {0,0,1}, .02f);
        check(f.correct(field(170+i*.36f), .02f), "continuous rotation must be accepted");
    }
    check(std::fabs(f.heading-720) < .1f, "heading must stay continuous over multiple turns");
    const float before = f.heading;
    check(!f.correct({3,0,0}, .02f), "large magnetic field rejected");
    check(!f.correct(field(260), .02f), "same-strength directional outlier rejected");
    check(f.heading == before, "rejected magnetometer cannot move heading");
    f.predict({0,0,100}, {0,0,1}, 2);
    check(f.heading == before, "long sensor gap cannot be integrated");

    HeadingFilter drift;
    drift.predict({0,0,0}, {0,0,1}, .02f);
    drift.correct(field(0), .02f);
    for (int i = 0; i < 10000; ++i) {
        drift.predict({0,0,.2f}, {0,0,1}, .02f);
        drift.correct(field(0), .02f);
    }
    check(drift.heading > 1 && drift.heading < 2.1f, "compass bounds accumulated gyro bias");
    drift.predict({0,0,0}, {1,0,1}, .02f);
    check(!drift.correct(field(0), .02f), "linear acceleration blocks tilt correction");

    // Body rolled 30 degrees, pitched 20, with no yaw: inverse attitude transform
    // of field {.3,0,.35}. Tilt compensation should preserve zero heading.
    HeadingFilter tilted;
    tilted.predict({0,0,0}, {0,0,1}, .02f);
    tilted.correct(field(0), .02f);
    const float r = 30/kRadToDeg, p = 20/kRadToDeg;
    const Vec3 a{-std::sin(p),std::sin(r)*std::cos(p),std::cos(r)*std::cos(p)};
    const Vec3 m{.3f*std::cos(p)-.35f*std::sin(p),
        .3f*std::sin(r)*std::sin(p)+.35f*std::sin(r)*std::cos(p),
        .3f*std::cos(r)*std::sin(p)+.35f*std::cos(r)*std::cos(p)};
    for (int i = 0; i < 100; ++i) {
        tilted.predict({0,0,0}, a, .02f);
        check(tilted.correct(m, .02f), "tilted magnetic field accepted");
    }
    check(std::fabs(tilted.heading) < .001f, "roll/pitch must not become yaw");

    MagCalibrator cal;
    MagCalibration result;
    for (int i = 0; i < 400; ++i) cal.add({1000,2000,3000});
    check(!cal.finish(result), "stationary calibration is rejected");
    cal = MagCalibrator{};
    for (int i = 0; i < 600; ++i) {
        const float t = (i%2) ? 1.0f : -1.0f;
        cal.add({100+t*1500, -200+t*1000, 300+t*2000});
    }
    check(cal.finish(result), "covered axes produce calibration");
    const auto corrected = result.apply({1600,800,2300});
    check(std::fabs(corrected.x-1500) < .01f && std::fabs(corrected.y-1500) < .01f &&
          std::fabs(corrected.z-1500) < .01f, "offset and per-axis scale recovered");
    result.scale.x = NAN;
    check(!result.valid(), "corrupted NVS calibration rejected");

    YawControl control;
    control.command(50,50);
    control.update(30,0,.02f);
    check(control.correction == 0, "straight drive captures current heading");
    control.command(60,60);
    control.update(35,0,.02f);
    check(control.correction < 0, "heading offset is corrected even at zero yaw rate");
    const int initial = control.correction;
    for (int i = 0; i < 50; ++i) control.update(35,0,.02f);
    check(control.correction < initial, "persistent error accumulates integral correction");
    control.command(50,-50);
    check(control.correction == 0, "intentional turn clears correction immediately");
    control.command(-50,-50);
    control.update(100,0,.02f);
    check(control.correction == 0, "reverse captures a new heading after a turn");
    control.update(100,20,.02f);
    check(control.correction < 0, "derivative opposes yaw before heading error develops");
    control.command(50,50);
    check(control.correction == 0, "direction reversal clears stale feedback");
    control.update(179,0,.02f);
    control.update(-179,0,.02f);
    check(control.correction == -4, "PID uses the shortest angular error across the wrap");
    control.update(0,0,1);
    check(control.correction == 0, "sensor gap clears feedback");
    control.update(30,0,.02f);
    check(control.correction == 0, "recovery captures a new heading");
    for (int i = 0; i < 500; ++i) control.update(80,0,.02f);
    check(control.correction == -40, "correction saturates");
    control.update(30,0,.02f);
    check(control.correction == 0, "saturated error does not wind up the integral");
    control.command(0,0);
    control.update(20,20,.02f);
    check(control.correction == 0, "zero command disables feedback");
    std::puts("heading fusion, calibration and yaw control OK");
}
