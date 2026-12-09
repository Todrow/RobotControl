#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "heading_filter.h"

namespace robot_imu {
// Set these to match the actual mounting. Keep a right-handed coordinate frame.
constexpr int kMpuAxes[3] = {1, 2, 3};
class MpuImu {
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
            Serial.println("Keep robot STILL for gyro calibration");
            mpuConfigured_ = true;
            ready_ = calibrateGyro();
            if (!ready_) Serial.println("Gyro will retry while the drive is neutral");
            break;
        }
        Serial.printf("IMU=%s\n", ready_ ? "OK" : (mpuConfigured_ ? "WAITING_FOR_ZERO" : "FAIL"));
        Serial.println("USB: m = MPU diagnostics");
        lastPoll_ = millis();
    }

    bool update(bool driveNeutral = false) {
        const uint32_t now = millis();
        if (static_cast<uint32_t>(now-lastPoll_) < 20) return false;
        const uint32_t elapsed = now-lastPoll_;
        lastPoll_ = now; // even on read failure: no busy retry or gap integration
        bool sample = false;
        if (mpuConfigured_) {
            Vec3 accel{}, gyro{};
            const bool readOk = readMpu(accel, gyro);
            if (!ready_) {
                if (!driveNeutral || elapsed > 100 || !readOk ||
                    !gyroZero_.add(accel, gyro)) {
                    gyroZero_ = {};
                } else if (gyroZero_.count >= kGyroRetrySamples) {
                    ready_ = gyroZero_.estimate(bias_, accelScale_);
                    gyroZero_ = {};
                    if (ready_) Serial.printf("Gyro zero recovered: %.3f %.3f %.3f dps\n",
                                              bias_.x, bias_.y, bias_.z);
                }
            } else if (readOk) {
                gyro = {gyro.x-bias_.x, gyro.y-bias_.y, gyro.z-bias_.z};
                dt = elapsed <= 100 && previousReadOk_ ? elapsed/1000.0f : 0;
                accel = {accel.x / accelScale_, accel.y / accelScale_, accel.z / accelScale_};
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
        return sample;
    }

    bool fresh() const {
        return ready_ && haveSample_ && previousReadOk_ &&
            static_cast<uint32_t>(millis()-lastGood_) < 100;
    }
    void printDiagnostics() {
        char line[64];
        const int n = snprintf(line, sizeof(line), "IMU:%d G:%.2f RATE:%.2f\n",
            fresh(), static_cast<double>(filter.heading), static_cast<double>(filter.rate));
        if (n > 0 && n < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= n)
            Serial.write(reinterpret_cast<const uint8_t*>(line), n);
    }
    HeadingFilter filter;
    float dt = 0;
private:
    // At 50 Hz, require two continuous seconds of stable samples for a retry.
    static constexpr unsigned kGyroRetrySamples = 100;
    struct GyroZero {
        Vec3 sum{0, 0, 0}, sum2{0, 0, 0};
        Vec3 firstAccel{0, 0, 0};
        unsigned count = 0;

        bool add(Vec3 accel, Vec3 gyro) {
            const float g = norm(accel);
            const bool nominalGravity = g >= .80f && g <= 1.20f;
            const bool doubledGravity = g >= 1.60f && g <= 2.40f;
            if ((!nominalGravity && !doubledGravity) || norm(gyro) > 8.0f) return false;
            if (count == 0) firstAccel = accel;
            const Vec3 delta{accel.x-firstAccel.x, accel.y-firstAccel.y, accel.z-firstAccel.z};
            if (norm(delta) > .12f * norm(firstAccel)) return false;
            sum = {sum.x+gyro.x, sum.y+gyro.y, sum.z+gyro.z};
            sum2 = {sum2.x+gyro.x*gyro.x, sum2.y+gyro.y*gyro.y, sum2.z+gyro.z*gyro.z};
            ++count;
            return true;
        }

        bool estimate(Vec3& bias, float& accelScale) const {
            const Vec3 mean{sum.x/count, sum.y/count, sum.z/count};
            // Genuine handling normally exceeds the sensor's at-rest noise.
            if (sum2.x/count-mean.x*mean.x > 4.0f || sum2.y/count-mean.y*mean.y > 4.0f ||
                sum2.z/count-mean.z*mean.z > 4.0f) return false;
            bias = mean;
            // Some modules report at the +/-2g scale despite the range setting.
            accelScale = norm(firstAccel) > 1.5f ? 2.0f : 1.0f;
            return true;
        }
    };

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
    bool readMpu(Vec3& accel, Vec3& gyro) {
        uint8_t data[14];
        if (!read(address_, 0x3B, data, sizeof(data))) return false;
        accel = {be(data)/8192.0f, be(data+2)/8192.0f, be(data+4)/8192.0f};
        gyro = {be(data+8)/65.5f, be(data+10)/65.5f, be(data+12)/65.5f};
        return std::fabs(gyro.x) < 495 && std::fabs(gyro.y) < 495 && std::fabs(gyro.z) < 495;
    }
    bool calibrateGyro() {
        GyroZero startup;
        for (int i = 0; i < 200; ++i) {
            Vec3 a{}, g{};
            if (!readMpu(a, g) || !startup.add(a, g)) startup = {};
            delay(5);
        }
        if (startup.count < 150 || !startup.estimate(bias_, accelScale_)) {
            Serial.printf("Gyro calibration failed: %u/200 consecutive stable samples\n", startup.count);
            return false;
        }
        Serial.printf("Gyro bias dps: %.3f %.3f %.3f\n", bias_.x,bias_.y,bias_.z);
        return true;
    }
    uint8_t address_ = 0x68;
    bool mpuConfigured_ = false, ready_ = false;
    bool previousReadOk_ = false, haveSample_ = false;
    uint32_t lastPoll_ = 0, lastGood_ = 0;
    float accelScale_ = 1.0f;
    Vec3 bias_{0, 0, 0};
    GyroZero gyroZero_;
};
} // namespace robot_imu
