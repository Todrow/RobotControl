#include "systems/esp32/motor_driver/heading_filter.h"
#include <cstdio>
#include <cstdlib>

using namespace robot_imu;
void check(bool ok, const char* message) {
    if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
int main() {
    HeadingFilter heading;
    for (int i = 0; i < 2000; ++i)
        heading.predict({0, 0, 18}, {0, 0, 1}, .02f);
    check(std::fabs(heading.heading - 720) < .1f, "heading stays continuous across two turns");
    const float before = heading.heading;
    heading.predict({0, 0, 100}, {0, 0, 1}, 2);
    check(heading.heading == before, "long sensor gap cannot be integrated");

    HeadingFilter tilted;
    const Vec3 gravity{0, .5f, .8660254f};
    tilted.predict({0, 5, 8.660254f}, gravity, .02f);
    check(std::fabs(tilted.rate - 10) < .01f, "gyro rotation projected using gravity");
    tilted.predict({0, 5, 8.660254f}, {1, .5f, .8660254f}, .02f);
    check(std::fabs(tilted.rate - 8.660254f) < .01f, "fall back to gyro Z during acceleration");

    YawControl control;
    control.command(50,50);
    control.update(50,.02f);
    check(control.correction == 40, "correction saturates");
    control.command(50,-50);
    check(control.correction == 0, "intentional turn clears correction immediately");
    control.command(-50,-50);
    control.update(2,.02f);
    check(control.correction > 0, "reverse straight drive has feedback");
    control.command(50,50);
    check(control.correction == 0, "direction reversal clears stale feedback");
    control.update(2,1);
    check(control.correction == 0, "sensor gap clears feedback");
    std::puts("MPU relative heading and yaw control OK");
}
