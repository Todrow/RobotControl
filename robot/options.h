#pragma once
// Every knob the robot server has, plus the command line that fills them in.
//
// Options are read once at startup and then only read, never written, so every
// thread may hold a const reference to the same struct. Keeping the parser here
// instead of in main.cpp leaves main.cpp as what it should be: wiring.

#include <cstdint>
#include <string>

#include "protocol.h"
#include "systems/rpi/drive/drive_config.h"
#include "systems/rpi/lidar/lidar_config.h"
#include "systems/rpi/servos/servo_config.h"

enum class VideoSource { Camera, Test, Disabled };

// Scan matching has no encoders to fall back on -- an ESP32 gyro, when one
// answers on the drive UART, only ever seeds the rotation search with a
// better starting guess (see control/auto/slam.h), it never shrinks these
// numbers -- so every one of them is still about how much movement the
// matcher is allowed to believe in between two revolutions, gyro or not.
struct SlamOptions {
    bool enabled = true;
    // A revolution with fewer usable points than this says nothing about where
    // the robot is -- matching it would be fitting noise.
    int min_points = 60;
    // Mean evidence under the scan, 0..1, below which the match is rejected:
    // pose stays put and the map is left alone. Too low and a bad match poisons
    // the map; too high and SLAM refuses to work in a sparse room.
    float min_score = 0.22f;
    // Half-width of the widest search, in metres and degrees. This is the most
    // the robot may have moved since the last scan; with no odometry it is a
    // pure guess, so it has to cover the fastest the robot can drive in one
    // lidar period, with margin.
    float search_radius_m = 0.60f;
    // Widened from 30: with no odometry a burst of pivoting is the one motion
    // that can put the true heading outside the window, and once it is outside,
    // the search around the stale seed cannot contain the answer -- the score
    // collapses and never recovers, however long the robot then stands still.
    // Stop-and-scan is what keeps a burst near 20 degrees; this is the margin
    // for when a burst overruns. Costs twice the candidates on the coarse pass.
    // A gyro, when it answers, already moves the seed to roughly where the
    // burst ended -- this margin is what is left over for a gyro that is
    // missing, stale, or simply wrong about how far the burst went.
    float search_radius_deg = 60.0f;
};

// How the robot drives itself, in either autonomous mode. Exploring and going
// to a point the operator tapped share every number here: they differ only in
// where the goal comes from, and two copies of "how close is close enough"
// would eventually disagree.
struct AutonomyOptions {
    // Autonomy drives slowly. The safety gate reacts within one command period,
    // but stopping distance is still real, and SLAM matches better at low speed.
    //
    // 0.31 is a floor found on the robot, not a preference: below roughly 31%
    // the wheels slip instead of turning and the robot cannot hold a heading.
    // Lowering this further does not make the robot gentler on SLAM, it makes it
    // unsteerable -- which is why the motion is paced by stop_and_scan.h instead.
    float speed = 0.31f;
    // Half the widest part of the hull -- the robot itself, nothing else.
    // Measured: the lidar sits at the centre and the body reaches 10 cm in every
    // direction. Keeping this to the bare hull matters because the map is built
    // from the lidar at that same centre, so a range reading and a distance on
    // the planner grid are the same quantity and can be compared directly.
    float robot_radius_m = 0.10f;
    // How much clear air to leave beyond the hull when routing past a wall.
    // Separate from the hull on purpose: one is a fact about the robot and the
    // other is a driving preference, and when they were a single number nobody
    // could change how cautiously the robot drives without also lying about how
    // big it is.
    //
    // The cost: inflation eats this much from BOTH jambs of a doorway, so a gap
    // narrower than twice the inflation cannot be routed through at all. At the
    // default the robot needs better than a 0.40 m opening.
    //
    // Chosen so that hull + margin lands on a whole number of grid cells -- 0.10
    // + 0.10 is exactly two 10 cm cells. Inflation can only work in whole cells,
    // so a clearance that does not divide evenly is silently rounded and the
    // number here stops describing what the robot actually does: 0.12 asked for
    // 0.22 m and got 0.20 m. Keep this a multiple of OccupancyGrid::kResolution,
    // and ask CostGrid::inflationM if you need the enforced figure anyway.
    float obstacle_margin_m = 0.10f;
    // Close enough to the goal to call it reached and pick the next one. Around
    // three grid cells, and loose on purpose: with no odometry the pose comes
    // entirely from scan matching, so insisting the robot land on one 10 cm cell
    // would demand an accuracy the sensors do not have, and it would circle a
    // goal it believes it keeps missing.
    float goal_tolerance_m = 0.25f;
    // Surcharge on a step into a cell nobody has looked at, as a multiple of the
    // step length: 0 makes the unknown as cheap as open floor, 1 makes it twice
    // the price. Unknown has to be drivable at all -- a point the operator taps
    // is unexplored by definition, and a planner confined to known floor could
    // never route there -- but a route over ground already seen is worth paying
    // a detour for, because it is the one the map can vouch for.
    float unknown_extra = 1.0f;
    // Ceiling on how far the explorer looks for candidates. Beyond this the
    // exponential below has already written the target off, and with unknown
    // drivable the search front is otherwise the whole 40 m grid.
    float max_travel_m = 20.0f;
    // How a frontier is scored:
    //
    //   value = revealed area * exp(-travel / distance_decay_m)
    //                         * exp(-turn_penalty * |angle to turn|)
    //
    // Exponentials rather than subtraction, because square metres of new map and
    // metres of driving are quantities of different kinds; subtracting them
    // means fitting a weight that has no meaning of its own. Multiplying by two
    // discounts does not: each says how much of a target value survives a given
    // amount of effort, and distance_decay_m is simply how far away a target has
    // to be to be worth e times less.
    //
    // The turn term is not in the reference implementation and is kept because
    // it is what stopped the robot spinning on the spot: a target behind the
    // robot costs a pivot, during which it maps nothing and the map slides under
    // it. Raise turn_penalty to make the robot more stubborn about its heading.
    float distance_decay_m = 3.0f;
    float turn_penalty = 0.6f;
    // Give up on a goal that has not been reached in this long and pick another.
    // Without it a goal the robot cannot quite get to would hold it forever.
    int goal_timeout_ms = 25000;
    // How often to rebuild the route. The GOAL is not reconsidered this often --
    // only the path to it -- so a longer period here just means the route is a
    // little staler, not that the robot dithers.
    int replan_period_ms = 700;
    // Floor on re-planning, for the case where the route has just been found to
    // cross a wall. That is worth reacting to before the period is up, but the
    // robot drives into unknown space by design, so without a floor every cell
    // that turns out to be a wall would trigger a full search on the next cycle
    // and planning would eat the processor.
    int min_replan_period_ms = 200;
    // Steering: how far off the path heading before turning in place instead of
    // driving an arc.
    float turn_in_place_deg = 35.0f;

    // How far the planner keeps the robot's centre from any wall. Since the map
    // is built from a lidar at that centre, this is directly comparable with the
    // braking zone's red threshold -- and it has to stay above it, or the
    // planner routes the robot through places the safety gate then refuses to
    // drive, and the robot stands still looking broken. parseOptions checks
    // exactly that and says so when it fails.
    float clearanceM() const noexcept { return robot_radius_m + obstacle_margin_m; }
};

struct RobotOptions {
    uint16_t command_port = proto::COMMAND_PORT;
    uint16_t telemetry_port = proto::TELEMETRY_PORT;
    uint16_t video_port = proto::VIDEO_PORT;
    std::string video_host;
    VideoSource video_source = VideoSource::Camera;
    int camera_index = 0;
    int width = 1280;
    int height = 720;
    int framerate = 30;
    int bitrate = 4000000;
    DriveOptions drive_uart;
    ServoOptions servos;
    LidarOptions lidar;
    SlamOptions slam;
    AutonomyOptions autonomy;
    // Map + autonomy commands travel on their own TCP channel, so the existing
    // command and telemetry protocols stay byte-for-byte what they were.
    uint16_t map_port = 5004;
    // Black-box log. Empty means: /mnt/blackbox if a filesystem is mounted
    // there, else ~/Documents/RobotControl (see main.cpp).
    std::string log_dir;
    int log_max_mb = 1024;
};

void printUsage(const char* executable);

// Fills `options` from argv. Prints its own diagnostics and returns false on the
// first bad value, leaving `options` partially written -- the caller exits.
bool parseOptions(int argc, char* argv[], RobotOptions& options);
