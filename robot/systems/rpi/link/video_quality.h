#pragma once
#include <chrono>
#include <algorithm>

// Fast reduction on congestion, slow recovery to avoid repeated camera restarts.
class VideoQualityPolicy {
public:
    using Clock = std::chrono::steady_clock;
    int observe(float delay_ms, bool retransmission, Clock::time_point now) {
        const int wanted = delay_ms > 250.0f ? 2 : (delay_ms > 80.0f || retransmission ? 1 : 0);
        if (wanted >= quality_) {
            quality_ = wanted; clean_since_ = now;
        } else if (now-clean_since_ >= std::chrono::seconds(10)) {
            --quality_; clean_since_ = now;
        }
        return quality_;
    }
private:
    int quality_ = 0;
    Clock::time_point clean_since_{};
};
