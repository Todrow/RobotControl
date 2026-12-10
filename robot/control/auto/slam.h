#pragma once
// SLAM: where am I, and what does the room look like.
//
// Local scan-to-map SLAM. An optional yaw delta from raw IMU or a fused ESP32
// heading helps rank rotations. Translation still comes from lidar.
// The map has no pose graph or loop closure.

#include <cstdint>
#include <optional>
#include <vector>

#include "control/auto/map_types.h"
#include "options.h"
#include "state.h"
#include "systems/rpi/lidar/scan.h"

class Slam {
public:
    explicit Slam(const SlamOptions& options) : options_(options) {}

    // A rejected scan leaves the pose, map and last accepted heading intact.
    bool update(const LaserScan& scan, std::optional<imu::Heading> heading = std::nullopt,
                bool stationary = false);
    bool updateWithImu(const LaserScan& raw, const std::vector<imu::Heading>& history,
                       bool stationary);

    // Throw the map away and start again, with the robot back at the origin.
    //
    // Everything derived from the grid goes with it -- the likelihood fields, the
    // known mask, the match score -- because a field left over from the old map
    // would have the very next scan matched against a room that is no longer
    // there. `started_` going false is what makes the next scan a first scan:
    // accepted without matching, and used to seed the new map.
    void reset();

    const Pose2D& pose() const noexcept { return pose_; }
    const OccupancyGrid& grid() const noexcept { return grid_; }
    std::optional<imu::Heading> acceptedHeading() const noexcept { return last_heading_; }
    float matchScore() const noexcept { return score_; }
    bool started() const noexcept { return started_; }

private:
    // Best pose near `seed` on a grid of offsets: `radius_xy` steps of `step_m`
    // in x and y, `radius_theta` steps of `step_rad` in heading. `coarse` picks
    // the low-resolution field for the wide first pass.
    Pose2D searchAround(const LaserScan& scan, const Pose2D& seed, float step_m, float step_rad,
                        int radius_xy, int radius_theta, bool coarse, float& best_score,
                        std::optional<float> heading_prior, float translation_limit) const;

    // Mean likelihood under the scan points, 0..1, measured only where the map
    // knows something. Returns 0 when too little of the scan overlaps the known
    // map to judge anything.
    float scoreAt(const LaserScan& scan, const Pose2D& pose, bool coarse) const;

    // Ray-cast every point: cells along the beam become free, the endpoint
    // becomes occupied, and the gaps between diverging beams are filled in.
    void integrate(const LaserScan& scan, const Pose2D& pose);

    // Clear the cells between the robot and a world point, without ever placing
    // a wall.
    void traceFree(int rx, int ry, float wx, float wy, std::vector<uint8_t>& observations);

    // Rebuild both search fields from the grid, after integration.
    void rebuildFields();

    const SlamOptions options_;
    Pose2D pose_;
    OccupancyGrid grid_;

    std::optional<imu::Heading> last_heading_;
    std::chrono::steady_clock::time_point last_scan_stamp_;

    // Likelihood field, 0..255 per cell, rebuilt from the grid after every
    // accepted scan. Scoring against raw log-odds does not work: a wall cell
    // holds +12 after one sighting and only saturates near +127 after a dozen,
    // so an honest match would score near zero early on -- exactly when the
    // robot most needs to keep tracking. Worse, a scan taken 5 cm further along
    // lands in the *next* cell and scores nothing at all. The field fixes both:
    // it normalises against the "decided" threshold rather than saturation, and
    // it spreads each wall over its neighbours so a near miss still counts.
    std::vector<uint8_t> field_;
    // 4x4 max-pooled copy of the field for the wide search: 16x less work, and
    // broad peaks a coarse step cannot fall between.
    std::vector<uint8_t> coarse_;

    // Which cells the map has an opinion about at all (free or occupied, as
    // opposed to never seen). Scoring counts a scan point only where the map can
    // actually agree or disagree with it -- see scoreAt(). Same 4x4 pooling for
    // the coarse pass, so a 20 cm search step does not fall into a hole.
    std::vector<uint8_t> known_;
    std::vector<uint8_t> coarse_known_;

    float score_ = 0.0f;
    bool started_ = false;
};

// SLAM thread: reads scans from RobotState, publishes pose + map snapshots.
void runSlam(const RobotOptions& options, RobotState& state);
