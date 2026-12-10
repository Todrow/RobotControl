#pragma once

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <string_view>
#include <vector>

#include "systems/esp32/imu_telemetry.h"
#include "tuning.h"

namespace imu {

inline bool parseLine(std::string_view line, Sample& result) noexcept {
    constexpr std::string_view prefix = "IMU:";
    if (line.substr(0, prefix.size()) != prefix) return false;
    line.remove_prefix(prefix.size());
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    const auto read = [&line](auto& value) {
        if (line.empty()) return false;
        const auto* start = line.data();
        const auto parsed = std::from_chars(start, start + line.size(), value);
        if (parsed.ec != std::errc{}) return false;
        line.remove_prefix(static_cast<size_t>(parsed.ptr - start));
        return true;
    };
    const auto comma = [&line] {
        if (line.empty() || line.front() != ',') return false;
        line.remove_prefix(1);
        return true;
    };
    Sample sample;
    if (!read(sample.millis) || !comma() || !read(sample.gyro_mdps) ||
        sample.gyro_mdps < -2000000 || sample.gyro_mdps > 2000000) return false;
    if (!line.empty()) {
        auto& m = sample.magnetic;
        if (!comma() || !read(m.x) || !comma() || !read(m.y) || !comma() || !read(m.z) ||
            !line.empty() || std::abs(static_cast<double>(m.x)) > 200000 ||
            std::abs(static_cast<double>(m.y)) > 200000 ||
            std::abs(static_cast<double>(m.z)) > 200000) return false;
        sample.has_magnetic_field = true;
    }
    result = sample;
    return true;
}

inline bool parseFusedHeading(std::string_view line, int32_t& centidegrees) noexcept {
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    if (line.substr(0, 2) != "G:") {
        if (line.substr(0, 2) != "S:") return false;
        const auto marker = line.find("|G:");
        if (marker == std::string_view::npos) return false;
        line.remove_prefix(marker + 1);
    }
    line.remove_prefix(2);
    if (!line.empty() && line.front() == '+') {
        line.remove_prefix(1);
        if (line.empty() || line.front() < '0' || line.front() > '9') return false;
    }
    if (line.empty()) return false;
    int32_t value = 0;
    const auto* end = line.data() + line.size();
    const auto parsed = std::from_chars(line.data(), end, value);
    if (parsed.ec != std::errc{} || parsed.ptr != end) return false;
    centidegrees = value;
    return true;
}

using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;
constexpr unsigned kMaxGapMs = tuning::imu::max_gap_ms;
constexpr auto kMaxAge = std::chrono::milliseconds(tuning::imu::max_age_ms);

struct Heading {
    Clock::time_point stamp;
    double radians = 0.0; // continuous within a segment
    uint64_t segment = 0;  // never difference headings across a dropped stream/reboot
};

inline std::optional<Heading> headingAt(const std::vector<Heading>& samples,
                                       Clock::time_point time) {
    const auto next = std::lower_bound(samples.begin(), samples.end(), time,
        [](const Heading& sample, Clock::time_point t) { return sample.stamp < t; });
    if (next != samples.end() && next->stamp == time) return *next;
    if (next == samples.begin() || next == samples.end()) return std::nullopt;
    const auto prev = next - 1;
    if (prev->segment != next->segment ||
        next->stamp - prev->stamp > std::chrono::milliseconds(kMaxGapMs)) return std::nullopt;
    const double fraction = std::chrono::duration<double>(time - prev->stamp).count() /
                            std::chrono::duration<double>(next->stamp - prev->stamp).count();
    return Heading{time, prev->radians + fraction * (next->radians - prev->radians), prev->segment};
}

class Orientation {
public:
    double rotationSince(const std::optional<Heading>& reference, Clock::time_point now) const {
        if (!reference) return 0;
        std::lock_guard<std::mutex> lock(mutex_);
        if (history_.empty()) return 0;
        const auto& latest = history_.back();
        if (latest.segment != reference->segment || latest.stamp <= reference->stamp ||
            now < latest.stamp || now - latest.stamp > kMaxAge) return 0;
        return latest.radians - reference->radians;
    }

    // The firmware integrates gyroscope readings. G frames have no MCU time,
    // so use reception time and start a fresh segment on a gap or sudden jump.
    bool publishFused(int32_t centidegrees, Clock::time_point stamp) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!history_.empty() && stamp <= history_.back().stamp) return false;
        const double radians = centidegrees * (kPi / 18000.0);
        const bool same_stream = fused_ && stamp - updated_at_ <= std::chrono::milliseconds(kMaxGapMs);
        const double max_delta = std::chrono::duration<double>(stamp - updated_at_).count() *
            (tuning::imu::fused_max_rate_deg_s * kPi / 180.0) + tuning::imu::fused_jump_margin_rad;
        if (!same_stream || std::abs(radians - angle_) > max_delta) ++segment_;
        fused_ = true;
        have_sample_ = false;
        angle_ = radians;
        updated_at_ = stamp;
        history_.push_back({stamp, angle_, segment_});
        trimHistory(stamp);
        return true;
    }

    // USB/UART data can arrive in batches. Anchor each batch at receipt of its
    // newest sample, distribute earlier acquisition times using MCU ticks.
    void publish(const std::vector<Sample>& batch, Clock::time_point received,
                 Clock::time_point last_drive_motion, float magnetic_reference_ut) {
        if (batch.empty()) return;
        std::lock_guard<std::mutex> lock(mutex_);
        fused_ = false;
        const auto newest = batch.back().millis;
        // A delayed batch is useful for recent history only. Visit the final
        // contiguous run so a reboot inside a batch never joins separate runs.
        size_t first = batch.size() - 1;
        const auto batch_window_ms = static_cast<uint32_t>(kMaxAge.count());
        while (first > 0 && batch[first].millis - batch[first-1].millis <= kMaxGapMs &&
               newest - batch[first-1].millis <= batch_window_ms) --first;
        if (have_sample_ && received - updated_at_ > kMaxAge) have_sample_ = false;
        for (size_t i = first; i < batch.size(); ++i) {
            const auto& sample = batch[i];
            const auto stamp = received - std::chrono::milliseconds(newest - sample.millis);
            advance(sample, stamp, last_drive_motion, magnetic_reference_ut);
        }
        trimHistory(received);
    }

    std::vector<Heading> recent(Clock::time_point now) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (history_.empty() || now - history_.back().stamp > kMaxAge) return {};
        return {history_.begin(), history_.end()};
    }

private:
    void trimHistory(Clock::time_point now) {
        while (!history_.empty() && now - history_.front().stamp > std::chrono::seconds(tuning::imu::history_s))
            history_.pop_front();
    }

    void advance(const Sample& sample, Clock::time_point stamp, Clock::time_point last_motion,
                 float magnetic_reference_ut) {
        const double rate = sample.gyro_mdps / 1000.0;
        const uint32_t elapsed_ms = sample.millis - last_tick_;
        if (have_sample_ && elapsed_ms == 0) return;
        if (!history_.empty() && stamp <= history_.back().stamp) return;
        if (!have_sample_ || elapsed_ms > kMaxGapMs ||
            stamp - updated_at_ > std::chrono::milliseconds(kMaxGapMs)) {
            have_sample_ = true;
            ++segment_;
            angle_ = 0.0;
            bias_ = 0.0;
            magnetic_offset_.reset();
            mag_time_.reset();
        } else {
            const double dt = elapsed_ms / 1000.0;
            if (stamp - last_motion > std::chrono::seconds(tuning::imu::bias_settle_s) &&
                std::abs(rate) < tuning::imu::bias_stationary_rate_deg_s &&
                std::abs(previous_rate_) < tuning::imu::bias_stationary_rate_deg_s)
                bias_ += -std::expm1(-dt / tuning::imu::bias_time_s) * (rate - bias_);
            angle_ += ((previous_rate_ + rate) / 2.0 - bias_) * (kPi / 180.0) * dt;
        }
        correctMagneticHeading(sample, stamp, magnetic_reference_ut);
        history_.push_back({stamp, angle_, segment_});
        last_tick_ = sample.millis;
        previous_rate_ = rate;
        updated_at_ = stamp;
    }

    void correctMagneticHeading(const Sample& sample, Clock::time_point stamp, float reference_ut) {
        if (!sample.has_magnetic_field || !(reference_ut > 0.0f)) return;
        const auto& m = sample.magnetic;
        const double horizontal = std::hypot(static_cast<double>(m.x), m.y);
        const double strength = std::hypot(horizontal, m.z);
        const double reference = static_cast<double>(reference_ut) * 1000.0;
        if (horizontal < reference * tuning::imu::magnetic_min_horizontal_ratio ||
            std::abs(strength - reference) > reference * tuning::imu::magnetic_strength_tolerance)
            return;
        // The fixed world field rotates in the opposite direction in chassis coordinates.
        const double magnetic_yaw = -std::atan2(static_cast<double>(m.y), m.x);
        if (!magnetic_offset_) {
            magnetic_offset_ = angle_ - magnetic_yaw;
            mag_time_ = stamp;
            return;
        }
        const double error = std::remainder(magnetic_yaw + *magnetic_offset_ - angle_, 2.0*kPi);
        const double dt = std::chrono::duration<double>(stamp - *mag_time_).count();
        mag_time_ = stamp;
        if (std::abs(error) > tuning::imu::magnetic_heading_tolerance_deg * kPi / 180.0) return;
        // Slow nudges correct drift without making a magnetic spike steer the map.
        const double correction = -std::expm1(-std::min(dt, tuning::imu::magnetic_max_step_s) /
                                               tuning::imu::magnetic_time_s) * error;
        const double limit = tuning::imu::magnetic_max_rate_deg_s * kPi / 180.0 * dt;
        angle_ += std::clamp(correction, -limit, limit);
    }

    mutable std::mutex mutex_;
    std::deque<Heading> history_;
    bool have_sample_ = false;
    bool fused_ = false;
    uint32_t last_tick_ = 0;
    uint64_t segment_ = 0;
    double angle_ = 0.0;
    double bias_ = 0.0;
    double previous_rate_ = 0.0;
    Clock::time_point updated_at_{};
    std::optional<double> magnetic_offset_;
    std::optional<Clock::time_point> mag_time_;
};

} // namespace imu
