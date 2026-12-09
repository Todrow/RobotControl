#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "heading_filter.h"

namespace robot_imu {
// Set these to match the actual mounting. Keep a right-handed coordinate frame.
constexpr int kMpuAxes[3] = {1, 2, 3};
// Compass mounting: sensor X points forward, sensor Y points down, so sensor Z
// points left (right-handed sensor frame). Convert to robot X=forward, Y=left,
// Z=up: robot X=+mag X, robot Y=+mag Z, robot Z=-mag Y.
constexpr int kMagAxes[3] = {1, 3, -2};
constexpr uint8_t kCompassAddress = 0x2C; // QMC5883P, NOT HMC5883L/QMC5883L

class ImuCompass {
public:
    void begin() {
        Wire.begin(8, 9);
        Wire.setClock(100000);
        Wire.setTimeOut(5); // bound broken-I2C latency; never wait for DRDY
        for (uint8_t candidate = 0x68; candidate <= 0x69; ++candidate) {
            uint8_t id = 0;
            if (!read(candidate, 0x75, &id, 1)) continue;
            Serial.printf("MPU addr=0x%02X WHO_AM_I=0x%02X\n", candidate, id);
            if (id != 0x68 && id != 0x70 && id != 0x71 && id != 0x73) continue;
            address_ = candidate;
            if (!write(address_, 0x6B, 0x80)) break;
            delay(100);
            if (!write(address_, 0x6B, 0x01)) break;
            delay(50);
            // gyro +/-500 dps, accel +/-4g, gyro DLPF 20 Hz, sample 200 Hz.
            if (!write(address_, 0x6C, 0) || !write(address_, 0x19, 4) ||
                !write(address_, 0x1A, 4) || !write(address_, 0x1B, 8) ||
                !write(address_, 0x1C, 8)) break;
            // MPU6500/925x accel filter is separate from the gyro filter.
            if (id != 0x68 && !write(address_, 0x1D, 4)) break;
            // USER_CTRL.I2C_MST_EN=0, INT_PIN_CFG.BYPASS_EN=1.
            // Re-established at EVERY boot; no separate MPU firmware required.
            if (!write(address_, 0x6A, 0) || !write(address_, 0x37, 2)) break;
            delay(50);
            uint8_t user = 0xff, pin = 0;
            if (!read(address_, 0x6A, &user, 1) || !read(address_, 0x37, &pin, 1) ||
                (user & 0x20) || !(pin & 2)) break;
            Serial.println("MPU bypass ON; keep robot STILL for gyro calibration");
            ready_ = calibrateGyro();
            break;
        }
        uint8_t id = 0;
        if (read(kCompassAddress, 0, &id, 1)) {
            Serial.printf("Compass addr=0x2C CHIP_ID=0x%02X (expected 0x80)\n", id);
            if (id == 0x80 && write(kCompassAddress, 0x0B, 0x80)) {
                delay(10);
                // QST QMC5883P Rev E, section 7.1: axis signs, +/-8G,
                // set/reset on, normal mode 200 Hz. Data order: X,Y,Z LE.
                magReady_ = write(kCompassAddress, 0x29, 0x06) &&
                    write(kCompassAddress, 0x0B, 0x08) && write(kCompassAddress, 0x0A, 0xCD);
            }
        }
        Preferences prefs;
        if (prefs.begin("robot-imu", true)) {
            MagCalibration stored;
            calibrated_ = prefs.getBytesLength("mag-v1") == sizeof(stored) &&
                prefs.getBytes("mag-v1", &stored, sizeof(stored)) == sizeof(stored) && stored.valid();
            if (calibrated_) calibration_ = stored;
            prefs.end();
        }
        Serial.printf("IMU=%s QMC5883P=%s mag_cal=%s\n", ready_ ? "OK" : "FAIL",
                      magReady_ ? "OK" : "FAIL", calibrated_ ? "saved" : "required");
        Serial.println("USB: c = 30s compass calibration (motors locked), m = diagnostics");
        lastPoll_ = millis();
    }

    bool update() {
        const uint32_t now = millis();
        if (static_cast<uint32_t>(now-lastPoll_) < 20) return false;
        const uint32_t elapsed = now-lastPoll_;
        lastPoll_ = now; // even on read failure: no busy retry or gap integration
        bool sample = false;
        if (ready_) {
            Vec3 accel{}, gyro{};
            if (readMpu(accel, gyro)) {
                gyro = {gyro.x-bias_.x, gyro.y-bias_.y, gyro.z-bias_.z};
                dt = elapsed <= 100 && previousReadOk_ ? elapsed/1000.0f : 0;
                filter.predict(axes(gyro, kMpuAxes), axes(accel, kMpuAxes), dt);
                previousReadOk_ = true;
                lastGood_ = now;
                haveSample_ = dt > 0; // gap/recovery sample must not retain old steering
                sample = dt > 0;
            } else {
                previousReadOk_ = false;
                haveSample_ = false;
            }
        }
        magUsed_ = false;
        Vec3 raw{};
        if (magReady_ && readMag(raw)) {
            lastRawMag_ = raw;
            lastMag_ = now;
            if (calibrating_) collector_.add(raw);
            else if (calibrated_ && sample) {
                Vec3 m = axes(calibration_.apply(raw), kMagAxes);
                magUsed_ = filter.correct({m.x/3750, m.y/3750, m.z/3750}, dt);
            }
        }
        if (calibrating_ && static_cast<uint32_t>(now-calStarted_) >= 30000) finishCalibration();
        return sample;
    }

    bool fresh() const {
        return ready_ && haveSample_ && previousReadOk_ && !calibrating_ &&
            static_cast<uint32_t>(millis()-lastGood_) < 100;
    }
    bool calibrating() const { return calibrating_; }
    bool startCalibration() {
        if (!magReady_) { Serial.println("No QMC5883P: check bypass, power, CHIP_ID; reboot after fixing"); return false; }
        collector_ = MagCalibrator{};
        calibrating_ = true;
        calStarted_ = millis();
        Serial.println("CAL: rotate assembled robot slowly around ALL 3 axes for 30s; motors locked");
        return true;
    }
    void printDiagnostics() {
        char line[128];
        const int n = snprintf(line, sizeof(line), "IMU:%d G:%.2f RATE:%.2f MAG:%d CAL:%d USE:%d RAW:%.0f,%.0f,%.0f\n",
            fresh(), static_cast<double>(filter.heading), static_cast<double>(filter.rate),
            magReady_ && static_cast<uint32_t>(millis()-lastMag_) < 200, calibrated_, magUsed_,
            static_cast<double>(lastRawMag_.x), static_cast<double>(lastRawMag_.y), static_cast<double>(lastRawMag_.z));
        if (n > 0 && n < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= n)
            Serial.write(reinterpret_cast<const uint8_t*>(line), n);
    }
    HeadingFilter filter;
    float dt = 0;
private:
    static bool write(uint8_t address, uint8_t reg, uint8_t value) {
        Wire.beginTransmission(address); Wire.write(reg); Wire.write(value);
        return Wire.endTransmission() == 0;
    }
    static bool read(uint8_t address, uint8_t reg, uint8_t* data, uint8_t len) {
        Wire.beginTransmission(address); Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom(address, len) != len) return false;
        for (uint8_t i = 0; i < len; ++i) data[i] = Wire.read();
        return true;
    }
    static int16_t be(const uint8_t* p) { return static_cast<int16_t>((uint16_t(p[0])<<8) | p[1]); }
    static int16_t le(const uint8_t* p) { return static_cast<int16_t>((uint16_t(p[1])<<8) | p[0]); }
    bool readMpu(Vec3& accel, Vec3& gyro) {
        uint8_t data[14];
        if (!read(address_, 0x3B, data, sizeof(data))) return false;
        accel = {be(data)/8192.0f, be(data+2)/8192.0f, be(data+4)/8192.0f};
        gyro = {be(data+8)/65.5f, be(data+10)/65.5f, be(data+12)/65.5f};
        // Saturated gyros must not seed the SLAM search with a fabricated rate.
        const float acceleration = norm(accel);
        // Some MPU6500 clones ignore the configured +/-4g range and still
        // report acceleration at the +/-2g scale.  Tilt only needs direction,
        // so normalize a nonzero vector; this removes that scale dependency.
        if (acceleration > .10f && acceleration < 20.0f) {
            accel.x /= acceleration;
            accel.y /= acceleration;
            accel.z /= acceleration;
        }
        return std::fabs(gyro.x) < 495 && std::fabs(gyro.y) < 495;
    }
    bool readMag(Vec3& raw) {
        uint8_t status = 0, data[6];
        if (!read(kCompassAddress, 0x09, &status, 1) || !(status & 1) || (status & 2)) return false;
        if (!read(kCompassAddress, 0x01, data, sizeof(data))) return false;
        raw = {static_cast<float>(le(data)), static_cast<float>(le(data+2)), static_cast<float>(le(data+4))};
        return std::fabs(raw.x) < 30000 && std::fabs(raw.y) < 30000 && std::fabs(raw.z) < 30000;
    }
    bool calibrateGyro() {
        Vec3 sum{0,0,0}, sum2{0,0,0};
        unsigned count = 0;
        unsigned accelOk = 0, gyroOk = 0, readOk = 0;
        for (int i = 0; i < 200; ++i) {
            Vec3 a{}, g{};
            if (readMpu(a,g)) {
                ++readOk;
                const float acceleration = norm(a);
                if (acceleration >= .60f && acceleration <= 1.40f) ++accelOk;
                if (acceleration >= .60f && acceleration <= 1.40f && norm(g) <= 20.0f) {
                    ++gyroOk;
                    sum = {sum.x+g.x,sum.y+g.y,sum.z+g.z};
                    sum2 = {sum2.x+g.x*g.x,sum2.y+g.y*g.y,sum2.z+g.z*g.z};
                    ++count;
                }
            }
            delay(5);
        }
        if (count < 150) {
            Serial.printf("Gyro calibration failed: reads=%u accel_ok=%u gyro_ok=%u/200\n",
                          readOk, accelOk, gyroOk);
            return false;
        }
        bias_ = {sum.x/count,sum.y/count,sum.z/count};
        const float varX = sum2.x/count-bias_.x*bias_.x;
        const float varY = sum2.y/count-bias_.y*bias_.y;
        const float varZ = sum2.z/count-bias_.z*bias_.z;
        // Cheap MPU6500 boards can show ~1 dps RMS noise while stationary.
        // Reject genuine handling/motion, but do not reject that sensor noise.
        if (varX > 4.0f || varY > 4.0f || varZ > 4.0f) {
            Serial.printf("Gyro calibration failed: motion/noise variance %.2f %.2f %.2f\n",
                          varX, varY, varZ);
            return false;
        }
        Serial.printf("Gyro bias dps: %.3f %.3f %.3f\n", bias_.x,bias_.y,bias_.z);
        return true;
    }
    void finishCalibration() {
        MagCalibration result;
        if (!collector_.finish(result)) {
            Serial.println("CAL rejected: insufficient 3-axis coverage or magnetic interference; old calibration kept");
        } else {
            calibration_ = result;
            calibrated_ = true;
            filter.resetMagReference();
            Preferences prefs;
            bool saved = false;
            if (prefs.begin("robot-imu", false)) {
                saved = prefs.putBytes("mag-v1", &result, sizeof(result)) == sizeof(result);
                prefs.end();
            }
            Serial.println(saved ? "CAL OK saved; put robot level and send fresh drive commands" : "CAL OK RAM only: NVS write failed");
        }
        calibrating_ = false;
    }
    uint8_t address_ = 0x68;
    bool ready_ = false, magReady_ = false, calibrated_ = false, calibrating_ = false;
    bool previousReadOk_ = false, haveSample_ = false, magUsed_ = false;
    uint32_t lastPoll_ = 0, lastGood_ = 0, lastMag_ = 0, calStarted_ = 0;
    Vec3 bias_{0,0,0}, lastRawMag_{0,0,0};
    MagCalibration calibration_;
    MagCalibrator collector_;
};
} // namespace robot_imu
