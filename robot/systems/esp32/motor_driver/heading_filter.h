#pragma once
#include <cmath>
#include <cstdint>

namespace robot_imu {
constexpr float kRadToDeg = 57.2957795131f;
struct Vec3 { float x, y, z; };
inline float norm(Vec3 v) { return std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z); }
inline float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float wrap(float deg) { return std::remainder(deg, 360.0f); }

// Signed 1-based sensor axes -> robot axes: X forward, Y left, Z up.
inline Vec3 axes(Vec3 v, const int (&map)[3]) {
    const float a[] = {v.x, v.y, v.z};
    float out[3];
    for (int i = 0; i < 3; ++i) out[i] = map[i] > 0 ? a[map[i]-1] : -a[-map[i]-1];
    return {out[0], out[1], out[2]};
}

struct MagCalibration {
    uint32_t version = 1;
    Vec3 offset{0,0,0};                 // raw QMC counts, before axis mapping
    Vec3 scale{1,1,1};
    bool valid() const {
        return version == 1 && std::isfinite(offset.x) && std::isfinite(offset.y) &&
            std::isfinite(offset.z) && std::fabs(offset.x) < 30000 &&
            std::fabs(offset.y) < 30000 && std::fabs(offset.z) < 30000 &&
            scale.x >= .2f && scale.x <= 5 && scale.y >= .2f && scale.y <= 5 &&
            scale.z >= .2f && scale.z <= 5;
    }
    Vec3 apply(Vec3 v) const {
        return {(v.x-offset.x)*scale.x, (v.y-offset.y)*scale.y, (v.z-offset.z)*scale.z};
    }
};

// Three-axis min/max calibration; rotate around ALL axes, not just on the floor.
// Compensates offset + diagonal scale, not a general soft-iron ellipsoid.
class MagCalibrator {
public:
    void add(Vec3 v) {
        lo_ = {std::fmin(lo_.x,v.x), std::fmin(lo_.y,v.y), std::fmin(lo_.z,v.z)};
        hi_ = {std::fmax(hi_.x,v.x), std::fmax(hi_.y,v.y), std::fmax(hi_.z,v.z)};
        ++count_;
    }
    bool finish(MagCalibration& out) const {
        const Vec3 r{(hi_.x-lo_.x)/2, (hi_.y-lo_.y)/2, (hi_.z-lo_.z)/2};
        // 3750 LSB/G at +/-8 G: require a plausible terrestrial field excursion.
        if (count_ < 300 || r.x < 375 || r.y < 375 || r.z < 375 ||
            r.x > 3750 || r.y > 3750 || r.z > 3750) return false;
        const float mean = (r.x+r.y+r.z)/3;
        out.version = 1;
        out.offset = {(hi_.x+lo_.x)/2, (hi_.y+lo_.y)/2, (hi_.z+lo_.z)/2};
        out.scale = {mean/r.x, mean/r.y, mean/r.z};
        return out.valid();
    }
private:
    Vec3 lo_{32767,32767,32767}, hi_{-32768,-32768,-32768};
    unsigned count_ = 0;
};

class HeadingFilter {
public:
    // accel is specific force in g; valid near rest, Z up. Reject strong tilts
    // and linear acceleration for magnetic correction. Gyro remains available.
    void predict(Vec3 gyro, Vec3 accel, float dt) {
        const float g = norm(accel);
        tiltValid_ = g > .85f && g < 1.15f && accel.z > .7f;
        if (tiltValid_) {
            roll_ = std::atan2(accel.y, accel.z);
            pitch_ = std::atan2(-accel.x, std::hypot(accel.y, accel.z));
        }
        rate = tiltValid_ ? (gyro.y*std::sin(roll_) + gyro.z*std::cos(roll_))/std::cos(pitch_) : gyro.z;
        if (dt > 0 && dt <= .1f && std::isfinite(rate)) heading += rate * dt;
    }
    bool correct(Vec3 magGauss, float dt) {
        const float field = norm(magGauss);
        if (!tiltValid_ || !std::isfinite(field) || field < .1f || field > 1.0f) return false;
        const float sr = std::sin(roll_), cr = std::cos(roll_);
        const float sp = std::sin(pitch_), cp = std::cos(pitch_);
        const float x = magGauss.x*cp + magGauss.y*sr*sp + magGauss.z*cr*sp;
        const float y = magGauss.y*cr - magGauss.z*sr;
        if (std::hypot(x,y) < .05f) return false;
        // Body magnetic vector rotates clockwise when robot turns CCW.
        const float compass = -std::atan2(y,x) * kRadToDeg;
        if (!referenced_) {
            offset_ = heading - compass;
            referenceField_ = field;
            referenced_ = true;
            return true; // establish relative heading without a discontinuity
        }
        if (field < referenceField_*.65f || field > referenceField_*1.35f) return false;
        const float error = wrap(compass + offset_ - heading);
        if (std::fabs(error) > 35 || dt <= 0 || dt > .1f) return false;
        // 10 s complementary time constant, correction capped at 1 degree/s.
        heading += clamp(error * dt / (10.0f + dt), -dt, dt);
        return true;
    }
    void resetMagReference() { referenced_ = false; }
    float heading = 0; // continuous, never wrapped: UART/SLAM uses differences
    float rate = 0;
private:
    bool tiltValid_ = false, referenced_ = false;
    float roll_ = 0, pitch_ = 0, offset_ = 0, referenceField_ = 0;
};

class YawControl {
public:
    // Speed changes and repeated straight commands keep the same heading.
    void command(int right, int left) {
        const int direction = right == left && right != 0 ? (right > 0 ? 1 : -1) : 0;
        if (direction != direction_ || direction == 0) reset();
        direction_ = direction;
    }
    void update(float heading, float rate, float dt) {
        if (!direction_ || !(dt > 0 && dt <= .1f) ||
            !std::isfinite(heading) || !std::isfinite(rate)) {
            reset();
            return;
        }
        if (!holding_) {
            target_ = heading;
            holding_ = true;
        }

        const float error = wrap(target_ - heading);
        // Differentiate the measurement directly using the gyro. A positive
        // output requests a counterclockwise turn in either drive direction.
        const float pd = kP * error - kD * rate;
        const float nextIntegral = clamp(integral_ + kI * error * dt,
                                         -kMaxCorrectionUs, kMaxCorrectionUs);
        const float nextOutput = pd + nextIntegral;
        // Integrate within the output limit or when the error unwinds I.
        if ((nextOutput <= kMaxCorrectionUs || nextIntegral < integral_) &&
            (nextOutput >= -kMaxCorrectionUs || nextIntegral > integral_))
            integral_ = nextIntegral;
        correction = static_cast<int>(std::lround(
            clamp(pd + integral_, -kMaxCorrectionUs, kMaxCorrectionUs)));
    }
    void reset() { holding_ = false; integral_ = 0; correction = 0; }
    int correction = 0;
private:
    // Output is the total differential correction in ESC pulse microseconds.
    static constexpr float kP = 2.0f;
    static constexpr float kI = 0.6f;
    static constexpr float kD = 0.35f;
    static constexpr float kMaxCorrectionUs = 40.0f;
    float target_ = 0, integral_ = 0;
    bool holding_ = false;
    int direction_ = 0;
};
} // namespace robot_imu
