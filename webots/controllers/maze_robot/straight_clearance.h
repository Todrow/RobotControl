#pragma once

#include "control/safety/drive_gate.h"
#include "control/safety/straight_clearance.h"

// For straight travel, sweep the leading edge and its rounded clearance
// margin along the direction of motion. A parallel side wall does not consume
// longitudinal stopping distance. Turning still uses the full swept circle.
inline bool straightBlocked(const LaserScan& scan, const SectorStatuses& sectors,
                            proto::Direction direction, const RobotFootprint& hull,
                            float clearance_m, float braking_m) {
    const unsigned driven = sectorsDrivenInto(direction);
    for (int i = 0; i < proto::SECTOR_COUNT; ++i)
        if ((driven & sectorBit(i)) && sectors[i] == proto::SectorStatus::Unknown) return true;

    return straightTravelMm(scan, direction == proto::Direction::BACKWARD, hull,
                            clearance_m * 1000) <= braking_m * 1000;
}
