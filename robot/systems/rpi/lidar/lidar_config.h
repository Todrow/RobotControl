#pragma once

#include <string>
#include "control/safety/footprint.h"
#include "tuning.h"
#include "control/safety/obstacle_check.h"

// How the sector distances are produced. `Device` measures with the real lidar
// (LDROBOT STL-19P on whichever serial port answers); `Simulated` publishes
// rays from a virtual room so the operator's display and the thresholds can be
// exercised without hardware; `Disabled` publishes nothing, leaving every
// sector Unknown.
enum class LidarSource { Device, Simulated, Disabled };

struct LidarOptions {
    RobotFootprint footprint;
    std::string device = tuning::lidar::device;  // Empty: discover USB serial ports; otherwise use only this port.
    float front_offset_deg = tuning::lidar::front_offset_deg;
    bool mirror_angle = tuning::lidar::mirror_angle;
    LidarSource source = LidarSource::Device;
    int period_ms = tuning::lidar::period_ms;   // How often the module publishes a fresh sample.
    int max_age_ms = tuning::lidar::max_age_ms;  // Older than this and the sample stops being trusted.
    // Apply the obstacle check to commands before they reach the drive.
    // --obstacle-no-enforce is available for sensor-only runs.
    bool enforce = tuning::safety::enforce_lidar;
    // The real device path (readDistances) clamps every sector to this: a reading
    // further out is dropped and a sector with no echo in range reads as exactly
    // this value. It has to sit above the widest the speed-scaled zone can grow
    // (red_max_mm + yellow_margin_mm), or a clear sector reads Red the moment the
    // closing speed pushes the zone past the clamp. SLAM uses its own, far wider
    // range and is unaffected.
    int sector_range_mm = tuning::lidar::sector_range_mm;
    // The red/yellow bands are speed-scaled: see BrakingZone in obstacle_check.h.
    int stop_clearance_mm = tuning::safety::stop_clearance_mm; // clear air beyond the measured rectangular hull
    BrakingZone zone;
};

inline bool validLidarOptions(const LidarOptions& options) noexcept {
    return options.period_ms > 0 && options.max_age_ms >= options.period_ms &&
           validBrakingZone(options.zone) &&
           static_cast<float>(options.sector_range_mm) >=
               options.zone.red_max_mm + options.zone.yellow_margin_mm;
}
