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
<<<<<<< HEAD
    check(Serial.output.find("IMU=OK")!=std::string::npos, "MPU initializes with no other I2C device");
=======
    check((Wire.regs[0x68][0x6a]&0x20)==0 && (Wire.regs[0x68][0x37]&2), "bypass enabled at startup");
    check(Wire.regs[0x2c][0x29]==6 && Wire.regs[0x2c][0x0b]==8 && Wire.regs[0x2c][0x0a]==0xcd,
          "QMC5883P vendor configuration through bypass");
    check(Serial.output.find("IMU=OK QMC5883P=OK")!=std::string::npos, "both sensor identities checked");
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
    tick();
    Wire.be(0x47,655); // +10 deg/s, big endian gyro Z
    const float h=imu.filter.heading;
    tick();
    check(std::fabs(imu.filter.heading-h-.21f)<.01f, "MPU gyro scaling and time integration");
    send("R:50%|L:50%\n");
    tick();
    check(yawControl.correction>0, "straight motion applies gyro correction");
    send("R:50%|L:-50%\n");
    check(yawControl.correction==0, "turn command removes correction without waiting for IMU");

    Serial1.output.clear();
    tick(80);
    check(Serial1.output.find("LIGHT:1024|MV:1234\n")!=std::string::npos &&
          Serial1.output.find("G:")!=std::string::npos, "light and heading use separate telemetry lines");
    const float beforeLoss=imu.filter.heading;
    Wire.shortMpu=true;
    Serial1.output.clear();
    tick(100);
    check(!imu.fresh() && Serial1.output.find("G:")==std::string::npos, "short I2C read suppresses heading");
    check(yawControl.correction==0, "sensor loss clears steering correction");
    tick(1000);
    Wire.shortMpu=false;
    tick();
    check(imu.filter.heading==beforeLoss, "recovery cannot integrate missed time");
    check(!imu.fresh(), "first recovery sample cannot retain stale steering");
    tick();
    check(imu.filter.heading>beforeLoss, "integration resumes after consecutive good samples");
<<<<<<< HEAD
=======
    Wire.magMissing=true;
    tick();
    check(imu.fresh(), "compass unplug does not disable gyro");
    Wire.magMissing=false;
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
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

<<<<<<< HEAD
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
=======
    Serial.feed("c"); loop();
    send("R:100%|L:100%\n");
    check(calibrationLock && !commandActive && lastRightPercent==0, "calibration blocks drive commands");
    // Cover the six axis extrema with plausible field vectors, enough fresh samples.
    for (int i=0;i<1500;++i) {
        Wire.le(1, i%6==0 ? 1500 : (i%6==1 ? -1500 : 0));
        Wire.le(3, i%6==2 ? 1500 : (i%6==3 ? -1500 : 0));
        Wire.le(5, i%6==4 ? 1500 : (i%6==5 ? -1500 : 0));
        tick();
    }
    check(!imu.calibrating() && calibrationLock, "motor lock remains after calibration completes");
    check(!Preferences::saved.empty(), "successful calibration saved to NVS");
    send("R:100%|L:100%\n");
    check(!commandActive, "no automatic motor restart after calibration");
    Serial.feed("a"); loop();
    send("R:100%|L:100%\n"); // discard first line (may have begun while locked)
    send("R:30%|L:30%\n");
    check(commandActive && lastRightPercent==30, "explicit unlock and fresh command resume drive");
    stopMotors(); commandActive=false;

    resetHardware();
    robot_imu::ImuCompass reboot;
    reboot.begin();
    check(Serial.output.find("mag_cal=saved")!=std::string::npos, "calibration survives reboot");
    fakeMillis+=20; reboot.update();
    fakeMillis+=20; reboot.update();
    // QMC status overflow and missing data must not get fused.
    Wire.regs[0x2c][9]=3;
    fakeMillis+=20; reboot.update(); Serial.output.clear(); reboot.printDiagnostics();
    check(Serial.output.find("USE:0")!=std::string::npos, "compass overflow rejected");
    Wire.regs[0x2c][9]=1;
    Wire.le(1,-1234); Wire.le(3,256); Wire.le(5,800);
    fakeMillis+=20; reboot.update(); Serial.output.clear(); reboot.printDiagnostics();
    check(Serial.output.find("RAW:-1234,256,800")!=std::string::npos,
          "QMC data uses signed little-endian XYZ, not HMC XZY");

    resetHardware(); Wire.failWrite=0x1b;
    robot_imu::ImuCompass failedWrite; failedWrite.begin();
    fakeMillis+=20; failedWrite.update();
    check(!failedWrite.fresh(), "failed gyro range configuration cannot report valid heading");
    resetHardware(); Wire.regs[0x68][0x75]=0x42;
    robot_imu::ImuCompass unknown; unknown.begin();
    fakeMillis+=20; unknown.update();
    check(!unknown.fresh(), "unknown MPU identity rejected");
    resetHardware(); Wire.regs[0x2c][0]=0x42;
    robot_imu::ImuCompass unknownMag; unknownMag.begin();
    check(!unknownMag.startCalibration(), "address alone does not identify QMC5883P");
    resetHardware(); Wire.be(0x47,1000);
    robot_imu::ImuCompass moving; moving.begin();
    fakeMillis+=20; moving.update();
    check(!moving.fresh(), "moving startup cannot calibrate gyro bias");
    std::puts("ESP32 sensors, bypass, telemetry, calibration lock and motor watchdog OK");
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
}
