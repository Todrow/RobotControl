#pragma once
// The autonomy channel: map, pose and plan out, mode and goal requests in.
// TCP, port 5004.
//
// Separate from protocol.h on purpose. That one carries fixed-size structs with
// no framing at all -- a reader takes exactly sizeof(T) bytes -- which works
// only while every message has one known size. A map does not: it is compressed,
// so its length changes every frame. Rather than retrofit framing onto the
// working teleoperation path and risk breaking it, this channel carries its own
// length-prefixed framing and leaves DesiredState and Telemetry untouched.
//
// Byte order is native little-endian, same assumption protocol.h already makes.
// Both ends are rebuilt together; there is no negotiation.

#include <cstdint>
#include <cstring>
#include <vector>

namespace mapproto {

constexpr uint16_t MAP_PORT = 5004;

// Robot -> control. One complete map plus what autonomy is doing about it.
constexpr uint16_t MSG_MAP = 1;
// Control -> robot. One byte: MODE_MANUAL or MODE_EXPLORE.
constexpr uint16_t MSG_MODE = 2;
// Control -> robot. GoalBody: drive to this world point. Entering "go there" is
// a goal, not a mode toggle -- there is no such thing as MODE_GOTO without a
// point, so asking for the mode and asking for the point cannot be two
// messages that could arrive apart.
constexpr uint16_t MSG_GOAL = 3;
// Control -> robot. No body: throw the map away and start mapping from here.
//
// The map frame is pinned to wherever the robot was when SLAM started, and
// without loop closure the drift in it only ever grows. Once the map has folded
// -- a corridor matched onto itself, a room drawn twice -- nothing downstream can
// recover: every pose, every goal and every route is expressed in a frame that
// no longer matches the building. Starting over is the only repair, so it is a
// button rather than a restart of the whole robot.
constexpr uint16_t MSG_RESET = 4;
constexpr uint16_t MSG_MEASURE = 5; // stationary light measurement at the current sticker
constexpr uint16_t MSG_INSPECT = 6; // uint16_t travel distance in centimetres
constexpr uint16_t MSG_CLEARANCE = 7; // uint16_t percent of base clearance
constexpr int MIN_CLEARANCE_PERCENT = 50;
constexpr int MAX_CLEARANCE_PERCENT = 300;
constexpr int MIN_INSPECTION_CM = 10;
constexpr int MAX_INSPECTION_CM = 300;

// What the robot is ACTUALLY doing, reported back in every map frame. The
// operator can cancel autonomy just by touching the stick, and the button on
// screen has to follow the robot rather than the other way round.
constexpr uint8_t MODE_MANUAL = 0;
constexpr uint8_t MODE_EXPLORE = 1;
constexpr uint8_t MODE_GOTO = 2;
constexpr uint8_t MODE_RETURN = 3;

// Every frame starts with this. `length` counts the payload only.
#pragma pack(push, 1)
struct FrameHeader {
    uint16_t type;
    uint32_t length;
};

// Fixed part of MSG_MAP. The run-length encoded cells follow it, and after
// those, `path_points` waypoints.
struct StopZones {
    float front_m, back_m, half_width_m; // footprint from lidar origin
    float margin_m, front_brake_m, back_brake_m;
    float turn_radius_m; // swept hull plus the active turn allowance
};

struct MapHeader {
    float pose_x;
    float pose_y;
    float pose_theta;   // radians, counter-clockwise
    float match_score;  // 0..1; below ~0.3 the pose is not trustworthy
    float resolution;   // metres per cell
    uint16_t cells;     // grid is cells x cells, origin at its centre
    uint32_t runs;      // number of (value, count) pairs that follow
    uint8_t mode;       // MODE_MANUAL / MODE_EXPLORE / MODE_GOTO
    // Where autonomy is heading and how it means to get there. Sent so the
    // operator sees the route rather than guessing from the robot's heading --
    // a robot that turns away from the goal to go round a wall looks broken
    // until you can see the path it is following.
    uint8_t have_goal;
    float goal_x;
    float goal_y;
    uint16_t path_points;
    StopZones zones; // zero when lidar protection is disabled or stale
};

// One run of identical cells. 0 = unknown, 1 = free, 2 = occupied.
struct CellRun {
    uint8_t value;
    uint16_t count;
};

// One waypoint of the planned route, in map-frame metres.
struct PathPoint {
    float x;
    float y;
};

// Body of MSG_GOAL: where the operator tapped, in map-frame metres.
struct GoalBody {
    float x;
    float y;
};
#pragma pack(pop)

static_assert(sizeof(FrameHeader) == 6);
static_assert(sizeof(MapHeader) == 66);
static_assert(sizeof(CellRun) == 3);
static_assert(sizeof(PathPoint) == 8);
static_assert(sizeof(GoalBody) == 8);

constexpr uint8_t CELL_UNKNOWN = 0;
constexpr uint8_t CELL_FREE = 1;
constexpr uint8_t CELL_OCCUPIED = 2;

// A route across a 40 m map is hundreds of cells long, and the operator cannot
// see the difference between every cell and every fourth. Thinning to this many
// keeps the frame small enough that the map stays the thing being sent.
constexpr uint16_t MAX_PATH_POINTS = 256;

// A partly explored 400x400 map is mostly one long run of unknown, so this
// turns 160 KB into a few kilobytes. Worst case -- a checkerboard -- it would
// expand to 3 bytes per cell, which is why the reader below refuses a run count
// that could not fit the grid.
inline std::vector<CellRun> encodeRuns(const std::vector<uint8_t>& cells) {
    std::vector<CellRun> runs;
    if (cells.empty()) return runs;
    uint8_t value = cells[0];
    uint32_t count = 1;
    for (size_t i = 1; i < cells.size(); ++i) {
        // 65535 is the widest run the count field holds; break and start another.
        if (cells[i] == value && count < 65535) {
            ++count;
            continue;
        }
        runs.push_back({value, static_cast<uint16_t>(count)});
        value = cells[i];
        count = 1;
    }
    runs.push_back({value, static_cast<uint16_t>(count)});
    return runs;
}

// Expands into exactly `expected` cells, or returns false. A frame that decodes
// to the wrong size is corrupt, and painting it would put walls in places the
// robot never saw.
inline bool decodeRuns(const std::vector<CellRun>& runs, size_t expected,
                       std::vector<uint8_t>& cells) {
    cells.clear();
    cells.reserve(expected);
    for (const CellRun& run : runs) {
        if (cells.size() + run.count > expected) return false;
        cells.insert(cells.end(), run.count, run.value);
    }
    return cells.size() == expected;
}

}  // namespace mapproto
