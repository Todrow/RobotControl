#pragma once
// Threshold policy: turns measured millimetres into the three-state verdict that
// travels in telemetry. Pure functions only -- no state, no I/O, no threads, so
// this is testable without a robot.
#include <array>
#include <cmath>

#include "protocol.h"
#include "tuning.h"
#include "systems/rpi/lidar/lidar_distances.h"

using SectorStatuses = std::array<proto::SectorStatus, proto::SECTOR_COUNT>;

// Per-sector closing speed in mm/s, indexed by proto::Sector: positive when the
// gap to that sector's nearest obstacle is shrinking.
using SectorSpeeds = std::array<float, proto::SECTOR_COUNT>;

// Two thresholds, so three bands: [0, red) is Red, [red, yellow) is Yellow, and
// anything further is Green. Tune on the real robot via the CLI, not by rebuilding.
struct ObstacleThresholds {
    float red_mm = tuning::safety::fixed_red_mm;
    float yellow_mm = tuning::safety::fixed_yellow_mm;
};

inline bool validThresholds(const ObstacleThresholds& thresholds) noexcept {
    return thresholds.red_mm > 0.0f && thresholds.yellow_mm > thresholds.red_mm;
}

// All distances here are gaps from the measured hull, not sensor ranges.
// Required gap = clearance + v * reaction_time + v^2 / (2 * deceleration).
// The speed/deceleration defaults are provisional until measured on the floor.
struct BrakingZone {
    float red_base_mm = tuning::safety::red_base_mm;
    float red_max_mm = tuning::safety::red_max_mm;
    float yellow_margin_mm = tuning::safety::yellow_margin_mm;
    float lookahead_s = tuning::safety::lookahead_s;
    float max_speed_mm_s = tuning::safety::max_speed_mm_s;
    float deceleration_mm_s2 = tuning::safety::deceleration_mm_s2;
};

inline bool validBrakingZone(const BrakingZone& zone) noexcept {
    return std::isfinite(zone.red_base_mm) && std::isfinite(zone.red_max_mm) &&
           std::isfinite(zone.yellow_margin_mm) && std::isfinite(zone.lookahead_s) &&
           std::isfinite(zone.max_speed_mm_s) && std::isfinite(zone.deceleration_mm_s2) &&
           zone.deceleration_mm_s2 > 0.0f && zone.red_base_mm > 0.0f && zone.red_max_mm >= zone.red_base_mm &&
           zone.yellow_margin_mm > 0.0f && zone.lookahead_s >= 0.0f &&
           zone.max_speed_mm_s > 0.0f;
}

// The effective thresholds for one sector, given the speed (mm/s, positive when
// the gap is shrinking) at which its nearest obstacle is closing. A non-positive
// speed -- stable gap, or backing away -- leaves the zone at red_base_mm.
inline ObstacleThresholds thresholdsFor(const BrakingZone& zone, float closing_mm_s) noexcept {
    const float extra = closing_mm_s > 0.0f ? zone.lookahead_s * closing_mm_s +
        closing_mm_s * closing_mm_s / (2.0f * zone.deceleration_mm_s2) : 0.0f;
    float red = zone.red_base_mm + extra;
    if (red > zone.red_max_mm) red = zone.red_max_mm;
    return {red, red + zone.yellow_margin_mm};
}

inline SectorStatuses unknownStatuses() {
    SectorStatuses statuses;
    statuses.fill(proto::SectorStatus::Unknown);
    return statuses;
}

// A non-finite or non-positive reading is missing data, not a clear path, so it
// stays Unknown instead of falling through to Green.
inline proto::SectorStatus classify(float millimetres,
                                    const ObstacleThresholds& thresholds) noexcept {
    if (!std::isfinite(millimetres) || millimetres <= 0.0f) return proto::SectorStatus::Unknown;
    if (millimetres <= thresholds.red_mm) return proto::SectorStatus::Red;
    if (millimetres < thresholds.yellow_mm) return proto::SectorStatus::Yellow;
    return proto::SectorStatus::Green;
}

// ObstacleState owns classification, for both acquisition and command updates.
inline SectorStatuses evaluate(const LidarDistances& distances,
                               const ObstacleThresholds& thresholds) {
    SectorStatuses statuses = unknownStatuses();
    for (int sector = 0; sector < proto::SECTOR_COUNT; ++sector)
        statuses[static_cast<size_t>(sector)] = classify(distanceAt(distances, sector), thresholds);
    return statuses;
}

// Same, but each sector is classified against its own speed-scaled thresholds:
// the red zone in a sector whose obstacle is closing fast reaches further out
// than in one whose gap is steady.
inline SectorStatuses evaluate(const LidarDistances& distances, const BrakingZone& zone,
                               const SectorSpeeds& closing_mm_s) {
    SectorStatuses statuses = unknownStatuses();
    for (int sector = 0; sector < proto::SECTOR_COUNT; ++sector) {
        const ObstacleThresholds thresholds =
            thresholdsFor(zone, closing_mm_s[static_cast<size_t>(sector)]);
        statuses[static_cast<size_t>(sector)] = classify(distanceAt(distances, sector), thresholds);
    }
    return statuses;
}
