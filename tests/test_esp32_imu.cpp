// Exercise the actual firmware with an emulated register bus and clock.
#include "systems/esp32/motor_driver/motor_driver_impl.h"
#include <cstdlib>

void check(bool ok,const char* why) {
    if (!ok) { std::fprintf(stderr,"FAIL: %s\n",why); std::exit(1); }
}
void tick(unsigned ms=20) { fakeMillis+=ms; loop(); }
void send(const char* s) { Serial1.feed(s); loop(); }
void resetHardware() { Wire.defaults(); Serial.output.clear(); }

int main() {
    resetHardware();
    setup();
    check(Serial.output.find("IMU=OK")!=std::string::npos, "MPU initializes with no other I2C device");
    tick();
    Wire.be(0x47,655); // +10 deg/s, big endian gyro Z
    const float h=imu.filter.heading;
    tick();
    check(std::fabs(imu.filter.heading-h-.21f)<.01f, "MPU gyro scaling and time integration");
    Wire.be(0x47,0);
    send("R:50%|L:50%\n");
    tick();
    const auto rightBase = fakeDuty[RIGHT_CHANNEL];
    const auto leftBase = fakeDuty[LEFT_CHANNEL];
    Wire.be(0x47,3275); // CCW disturbance, +50 deg/s
    tick();
    check(yawControl.correction < 0 && fakeDuty[RIGHT_CHANNEL] < rightBase &&
          fakeDuty[LEFT_CHANNEL] > leftBase, "forward PWM opposes CCW yaw with swapped channels");
    Wire.be(0x47,0);
    send("R:50%|L:-50%\n");
    check(yawControl.correction==0, "turn command removes correction without waiting for IMU");

    Serial1.output.clear();
    tick(80);
    check(Serial1.output.find("LIGHT:1024|MV:1234\n")!=std::string::npos &&
          Serial1.output.find("G:")!=std::string::npos, "light and heading use separate telemetry lines");
    send("R:-50%|L:-50%\n");
    tick();
    const auto rightReverse = fakeDuty[RIGHT_CHANNEL];
    const auto leftReverse = fakeDuty[LEFT_CHANNEL];
    Wire.be(0x47,3275);
    tick();
    check(yawControl.correction < 0 && fakeDuty[RIGHT_CHANNEL] < rightReverse &&
          fakeDuty[LEFT_CHANNEL] > leftReverse, "reverse PWM also opposes CCW yaw");
    const float beforeLoss=imu.filter.heading;
    Wire.shortMpu=true;
    Serial1.output.clear();
    tick(100);
    check(!imu.fresh() && Serial1.output.find("G:")==std::string::npos, "short I2C read suppresses heading");
    check(yawControl.correction==0 && fakeDuty[RIGHT_CHANNEL] == rightReverse &&
          fakeDuty[LEFT_CHANNEL] == leftReverse, "sensor loss restores the uncorrected drive PWM");
    tick(1000);
    Wire.shortMpu=false;
    tick();
    check(imu.filter.heading==beforeLoss, "recovery cannot integrate missed time");
    check(!imu.fresh(), "first recovery sample cannot retain stale steering");
    tick();
    check(imu.filter.heading>beforeLoss, "integration resumes after consecutive good samples");
    send("R:50%|L:50%\n");
    fakeMillis=lastCommandMs+495;
    Wire.readDelay=5;
    check(commandActive, "command still active just before deadline");
    loop(); // reads carry millis past the deadline AFTER the first timeout check
    check(!commandActive && lastRightPercent==0 && lastLeftPercent==0,
          "sensor work cannot leave an expired motor command active");
    const uint32_t neutral=1500u*((1u<<14)-1)/20000u;
    check(fakeDuty[0]==neutral && fakeDuty[1]==neutral, "timeout outputs neutral PWM on both channels");
    Wire.readDelay=0;

    resetHardware(); Wire.failWrite=0x1b;
    robot_imu::MpuImu failedWrite; failedWrite.begin();
    fakeMillis+=20; failedWrite.update();
    check(!failedWrite.fresh(), "failed gyro range configuration cannot report valid heading");
    resetHardware(); Wire.regs[0x68][0x75]=0x42;
    robot_imu::MpuImu unknown; unknown.begin();
    fakeMillis+=20; unknown.update();
    check(!unknown.fresh(), "unknown MPU identity rejected");
    resetHardware(); Wire.be(0x3f, 16384);
    robot_imu::MpuImu doubledScale;
    doubledScale.begin();
    for (int i = 0; i < 2; ++i) { fakeMillis += 20; doubledScale.update(true); }
    check(doubledScale.fresh(), "MPU with doubled acceleration sensitivity can calibrate");
    resetHardware(); Wire.be(0x3f, 4096);
    robot_imu::MpuImu accelerated;
    accelerated.begin();
    fakeMillis += 20;
    accelerated.update(true);
    check(!accelerated.fresh(), "acceleration far from expected gravity cannot calibrate");
    resetHardware(); Wire.be(0x47,1000);
    robot_imu::MpuImu moving; moving.begin();
    fakeMillis+=20; moving.update();
    check(!moving.fresh(), "moving startup cannot calibrate gyro bias");
    Wire.be(0x47,66);
    for (int i=0; i<120; ++i) { fakeMillis+=20; moving.update(false); }
    check(!moving.fresh(), "non-neutral drive cannot recalibrate gyro");
    for (int i=0; i<60; ++i) { fakeMillis+=20; moving.update(true); }
    Wire.be(0x47,1000);
    fakeMillis+=20; moving.update(true);
    Wire.be(0x47,66);
    for (int i=0; i<60; ++i) { fakeMillis+=20; moving.update(true); }
    check(!moving.fresh(), "movement cancels partially collected samples");
    for (int i=0; i<42; ++i) { fakeMillis+=20; moving.update(true); }
    check(moving.fresh() && std::fabs(moving.filter.rate)<.01f,
          "gyro automatically recovers its zero after two quiet seconds");
    std::puts("ESP32 MPU, telemetry, gyro zero and motor watchdog OK");
}
