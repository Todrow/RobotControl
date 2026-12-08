#pragma once
// Safety gate: the published per-sector verdict decides which drive commands the
// robot is allowed to run. A command that would push the hull into a sector the
// lidar has flagged Red is turned into a STOP before it reaches the UART.
//
// Pure functions only -- no state, no I/O, no threads -- so the Direction ->
// sector mapping is testable without a robot. The verdict itself and the
// thresholds behind it live in obstacle_check.h; this file never re-derives
// them, it only decides how a heading relates to the six sectors.
#include <array>

#include "protocol.h"
#include "control/safety/obstacle_check.h"

// Missing data and Red both forbid motion. STOP is always available.
inline bool sectorForbidsMotion(proto::SectorStatus status) noexcept {
    return status == proto::SectorStatus::Red || status == proto::SectorStatus::Unknown;
}

inline constexpr unsigned sectorBit(int sector) noexcept {
    return 1u << static_cast<unsigned>(sector);
}

// The sectors a direction drives the hull INTO, as a bitmask. This is the one
// table relating a heading to the six sectors, and everything that needs the
// relation reads it from here: the gate below, to decide what to refuse, and the
// braking zone's commanded-speed floor, to decide which sectors are actually
// being approached. Two copies of this mapping would be two chances to disagree
// about which way the robot is pointing.
//
// Forward/reverse include both leading corners; pivots check the entire swept hull.
inline unsigned sectorsDrivenInto(proto::Direction direction) noexcept {
    switch (direction) {
        case proto::Direction::FORWARD:
            return sectorBit(proto::SECTOR_FORWARD) | sectorBit(proto::SECTOR_FORWARD_LEFT) |
                   sectorBit(proto::SECTOR_FORWARD_RIGHT);
        case proto::Direction::BACKWARD:
            return sectorBit(proto::SECTOR_BACK) | sectorBit(proto::SECTOR_BACK_LEFT) |
                   sectorBit(proto::SECTOR_BACK_RIGHT);
        case proto::Direction::FORWARD_RIGHT:
        case proto::Direction::FORWARD_LEFT:
        case proto::Direction::BACKWARD_RIGHT:
        case proto::Direction::BACKWARD_LEFT:
        case proto::Direction::LEFT:
        case proto::Direction::RIGHT:
            return (1u << proto::SECTOR_COUNT) - 1u;
        case proto::Direction::STOP:
            return 0;
    }
    return 0;
}

// Any rotation, including arcs, checks the whole swept circle: the opposite
// corner can also move toward a wall while the robot is turning.
inline bool motionForbidden(proto::Direction direction, const SectorStatuses& sectors) noexcept {
    const unsigned driven = sectorsDrivenInto(direction);
    for (int sector = 0; sector < proto::SECTOR_COUNT; ++sector) {
        if ((driven & sectorBit(sector)) == 0) continue;
        if (sectorForbidsMotion(sectors[static_cast<size_t>(sector)])) return true;
    }
    return false;
}

// The command the drive should actually execute: the caller's command unchanged,
// or a full STOP when that command would drive the hull into a Red sector. The
// operator's other options -- reverse, pivot in place -- are left untouched, so
// this stops the robot without trapping it.
inline proto::DriveCommand gateDriveCommand(const proto::DriveCommand& command,
                                            const SectorStatuses& sectors) noexcept {
    if (motionForbidden(command.direction, sectors)) return {proto::Direction::STOP, 0.0f};
    return command;
}
