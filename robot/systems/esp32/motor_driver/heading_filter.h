#pragma once
#include <cmath>
#include <cstdint>

namespace robot_imu {
struct Vec3 { float x, y, z; };
inline float norm(Vec3 v) { return std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z); }
inline float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// Signed 1-based sensor axes -> robot axes: X forward, Y left, Z up.
inline Vec3 axes(Vec3 v, const int (&map)[3]) {
    const float a[] = {v.x, v.y, v.z};
    float out[3];
    for (int i = 0; i < 3; ++i) out[i] = map[i] > 0 ? a[map[i]-1] : -a[-map[i]-1];
    return {out[0], out[1], out[2]};
}

class HeadingFilter {
public:
    // Use gravity for the yaw-rate projection when the acceleration is near 1g.
    void predict(Vec3 gyro, Vec3 accel, float dt) {
        const float g = norm(accel);
        rate = gyro.z;
        if (g > .85f && g < 1.15f && accel.z > .7f) {
            const float roll = std::atan2(accel.y, accel.z);
            const float pitch = std::atan2(-accel.x, std::hypot(accel.y, accel.z));
            rate = (gyro.y * std::sin(roll) + gyro.z * std::cos(roll)) / std::cos(pitch);
        }
        if (dt > 0 && dt <= .1f && std::isfinite(rate)) heading += rate * dt;
    }
    float heading = 0; // continuous, never wrapped: UART/SLAM uses differences
    float rate = 0;
};

class YawControl {
public:
    // Command sign changes, intentional turns, stop and sensor loss clear I.
    void command(int right, int left) {
        const int direction = right == left && right != 0 ? (right > 0 ? 1 : -1) : 0;
        if (direction != direction_ || direction == 0) reset();
        direction_ = direction;
    }
    void update(float rate, float dt) {
        if (!direction_ || dt <= 0 || dt > .1f || !std::isfinite(rate)) { reset(); return; }
        integral_ = clamp(integral_ + rate*dt, -40/.15f, 40/.15f);
        correction = static_cast<int>(clamp(6*rate + .15f*integral_, -40, 40));
    }
    void reset() { integral_ = 0; correction = 0; }
    int correction = 0;
private:
    float integral_ = 0;
    int direction_ = 0;
};
} // namespace robot_imu
