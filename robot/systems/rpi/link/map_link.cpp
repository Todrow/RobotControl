#include "systems/rpi/link/socket_utils.h"
#include "tuning.h"

#include "systems/rpi/link/map_link.h"
#include <cmath>

#include <chrono>
#include <cstdio>
#include <vector>

#include "map_protocol.h"

namespace {

// Twice a second. The map is for the operator eyes, not for control, and a
// 400x400 grid does not change meaningfully faster than that.
constexpr auto kMapPeriod = std::chrono::milliseconds(tuning::server::map_period_ms);
// How long to wait on an incoming request before going back to sending. Short
// enough that a button press or a tap is acted on within one frame.
constexpr auto kPollTimeout = std::chrono::milliseconds(20);

uint8_t wireMode(ControlMode mode) noexcept {
    switch (mode) {
        case ControlMode::Explore: return mapproto::MODE_EXPLORE;
        case ControlMode::Goto: return mapproto::MODE_GOTO;
        case ControlMode::Return: return mapproto::MODE_RETURN;
        case ControlMode::Manual: break;
    }
    return mapproto::MODE_MANUAL;
}

// Grid -> the three-state cells the wire format carries. The log-odds detail is
// deliberately dropped: the operator needs to see wall / floor / unseen, and
// sending 160 KB of signed bytes instead of a few KB of runs would not tell them
// anything more.
std::vector<uint8_t> flatten(const OccupancyGrid& grid) {
    std::vector<uint8_t> cells;
    cells.reserve(static_cast<size_t>(OccupancyGrid::kCells) * OccupancyGrid::kCells);
    for (int cy = 0; cy < OccupancyGrid::kCells; ++cy) {
        for (int cx = 0; cx < OccupancyGrid::kCells; ++cx) {
            switch (grid.cell(cx, cy)) {
                case Cell::Free: cells.push_back(mapproto::CELL_FREE); break;
                case Cell::Occupied: cells.push_back(mapproto::CELL_OCCUPIED); break;
                case Cell::Unknown: cells.push_back(mapproto::CELL_UNKNOWN); break;
            }
        }
    }
    return cells;
}

// Every Nth waypoint, plus the last one. A route across the map is hundreds of
// 10 cm cells long and the operator cannot see the difference; the last point
// is kept unconditionally because that is where the line has to end for the
// drawn route to reach the goal marker.
std::vector<mapproto::PathPoint> thin(const std::vector<WorldPoint>& path) {
    std::vector<mapproto::PathPoint> points;
    if (path.empty()) return points;
    const size_t stride =
        (path.size() + mapproto::MAX_PATH_POINTS - 1) / mapproto::MAX_PATH_POINTS;
    for (size_t i = 0; i < path.size(); i += stride) points.push_back({path[i].x, path[i].y});
    const WorldPoint& last = path.back();
    if (!points.empty() && points.back().x == last.x && points.back().y == last.y) return points;
    // Overwrite rather than append once the array is full, so the count the
    // reader validates against can never be exceeded by one.
    if (points.size() < mapproto::MAX_PATH_POINTS)
        points.push_back({last.x, last.y});
    else
        points.back() = {last.x, last.y};
    return points;
}

std::vector<uint8_t> buildFrame(const MapSnapshot& snapshot, ControlMode mode,
                                const AutonomyPlan& plan, const mapproto::StopZones& zones) {
    const std::vector<mapproto::CellRun> runs = mapproto::encodeRuns(flatten(snapshot.grid));
    const std::vector<mapproto::PathPoint> path = thin(plan.path);

    mapproto::MapHeader header{};
    header.zones = zones;
    header.pose_x = snapshot.pose.x;
    header.pose_y = snapshot.pose.y;
    header.pose_theta = snapshot.pose.theta;
    header.match_score = snapshot.match_score;
    header.resolution = OccupancyGrid::kResolution;
    header.cells = static_cast<uint16_t>(OccupancyGrid::kCells);
    header.runs = static_cast<uint32_t>(runs.size());
    header.mode = wireMode(mode);
    header.have_goal = plan.have_goal ? 1 : 0;
    header.goal_x = plan.goal.x;
    header.goal_y = plan.goal.y;
    header.path_points = static_cast<uint16_t>(path.size());

    const size_t payload = sizeof(header) + runs.size() * sizeof(mapproto::CellRun) +
                           path.size() * sizeof(mapproto::PathPoint);
    mapproto::FrameHeader frame{mapproto::MSG_MAP, static_cast<uint32_t>(payload)};

    std::vector<uint8_t> bytes;
    bytes.resize(sizeof(frame) + payload);
    size_t offset = 0;
    std::memcpy(bytes.data() + offset, &frame, sizeof(frame));
    offset += sizeof(frame);
    std::memcpy(bytes.data() + offset, &header, sizeof(header));
    offset += sizeof(header);
    if (!runs.empty()) {
        const size_t size = runs.size() * sizeof(mapproto::CellRun);
        std::memcpy(bytes.data() + offset, runs.data(), size);
        offset += size;
    }
    if (!path.empty())
        std::memcpy(bytes.data() + offset, path.data(), path.size() * sizeof(mapproto::PathPoint));
    return bytes;
}

// One request from the operator. False means the frame was malformed and the
// connection has to come down -- there is no resynchronisation in a stream with
// no message boundaries beyond the lengths themselves.
bool handleRequest(net::Socket& client, const mapproto::FrameHeader& header, RobotState& state) {
    if (header.type == mapproto::MSG_CLEARANCE && header.length == sizeof(uint16_t)) {
        uint16_t percent = 0;
        if (net::recvExact(client.get(), &percent, sizeof(percent), net::Clock::now() +
                           std::chrono::seconds(1), state.running) != net::IoResult::Ok) return false;
        if (percent < mapproto::MIN_CLEARANCE_PERCENT || percent > mapproto::MAX_CLEARANCE_PERCENT)
            return false;
        state.obstacles.setClearancePercent(percent);
        return true;
    }
    if (header.type == mapproto::MSG_INSPECT && header.length == sizeof(uint16_t)) {
        uint16_t cm = 0;
        if (net::recvExact(client.get(), &cm, sizeof(cm),
                           net::Clock::now() + std::chrono::seconds(1), state.running) != net::IoResult::Ok)
            return false;
        if (cm < mapproto::MIN_INSPECTION_CM || cm > mapproto::MAX_INSPECTION_CM) return false;
        if (!state.command_link_up.load() || state.mode.load() != ControlMode::Manual) return true;
        state.inspection_distance_cm.store(cm);
        state.mode_requested.store(ControlMode::Explore);
        std::printf("[inspection] operator requested %u cm\n", static_cast<unsigned>(cm));
        return true;
    }
    if (header.type == mapproto::MSG_MEASURE && header.length == 0) {
        const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            net::Clock::now().time_since_epoch()).count();
        state.mode_requested.store(ControlMode::Manual);
        constexpr auto settle = std::chrono::milliseconds(tuning::inspection::manual_settle_ms);
        constexpr auto hold = std::chrono::milliseconds(tuning::inspection::manual_hold_ms);
        constexpr auto timeout = std::chrono::milliseconds(tuning::inspection::manual_timeout_ms);
        state.measurement_ready_after_ns.store(now_ns + std::chrono::nanoseconds(settle).count());
        state.measurement_hold_until_ns.store(now_ns + std::chrono::nanoseconds(hold).count());
        state.measurement_deadline_ns.store(now_ns + std::chrono::nanoseconds(timeout).count());
        state.measurement_requested.fetch_add(1);
        return true;
    }
    if (header.type == mapproto::MSG_MODE && header.length == 1) {
        uint8_t wanted = 0;
        if (net::recvExact(client.get(), &wanted, sizeof(wanted),
                           net::Clock::now() + std::chrono::seconds(1),
                           state.running) != net::IoResult::Ok)
            return false;
        // A request, not a decision: the control loop reads this and decides, so
        // the operator taking the stick still wins.
        if (wanted == mapproto::MODE_EXPLORE) {
            if (!state.command_link_up.load() || state.mode.load() != ControlMode::Manual) return true;
            state.inspection_distance_cm.store(0);
        } else if (wanted != mapproto::MODE_MANUAL) {
            return false;
        }
        state.mode_requested.store(wanted == mapproto::MODE_EXPLORE ? ControlMode::Explore
                                                                   : ControlMode::Manual);
        std::printf("[map] operator requested %s\n",
                    wanted == mapproto::MODE_EXPLORE ? "EXPLORE" : "MANUAL");
        return true;
    }

    if (header.type == mapproto::MSG_GOAL && header.length == sizeof(mapproto::GoalBody)) {
        mapproto::GoalBody body{};
        if (net::recvExact(client.get(), &body, sizeof(body),
                           net::Clock::now() + std::chrono::seconds(1),
                           state.running) != net::IoResult::Ok)
            return false;
        if (!std::isfinite(body.x) || !std::isfinite(body.y) ||
            std::fabs(body.x) >= 19.0f || std::fabs(body.y) >= 19.0f) return false;
        if (!state.command_link_up.load()) return true;
        // The point first, the mode second. Autonomy reads them in that order
        // too, so there is no instant at which it is in Goto with nowhere named.
        state.goal_request.post(WorldPoint{body.x, body.y});
        state.mode_requested.store(ControlMode::Goto);
        std::printf("[map] operator requested GOTO (%+.2f, %+.2f)\n",
                    static_cast<double>(body.x), static_cast<double>(body.y));
        return true;
    }

    if (header.type == mapproto::MSG_RESET && header.length == 0) {
        // Autonomy has to stop first, and it stops by being handed back rather
        // than by being told to pause: a goal and a route are coordinates in the
        // frame that is about to be thrown away, and driving the remains of a
        // plan through a new map is how a robot walks into a wall it can no
        // longer see. The operator asked for a clean start, so they get one in
        // manual.
        state.mode_requested.store(ControlMode::Manual);
        state.goal_request.clear();
        state.slam_reset_requested.store(true);
        std::printf("[map] operator requested SLAM RESET\n");
        return true;
    }

    std::fprintf(stderr, "[map] unexpected frame type %u length %u; closing\n",
                 static_cast<unsigned>(header.type), static_cast<unsigned>(header.length));
    return false;
}

}  // namespace

void runMapLink(const RobotOptions& options, RobotState& state) {
    net::Socket server = net::listenOn(options.map_port);
    if (!server) {
        std::fprintf(stderr, "[map] cannot listen on %u (socket error %d)\n",
                     static_cast<unsigned>(options.map_port), net::lastError());
        state.abort();
        return;
    }
    std::printf("[map] autonomy channel on %u; map twice a second\n",
                static_cast<unsigned>(options.map_port));

    while (state.running.load()) {
        net::Socket client;
        std::string peer;
        const auto accepted =
            net::acceptClient(server.get(), client, peer,
                              net::Clock::now() + std::chrono::milliseconds(200), state.running);
        if (accepted == net::IoResult::Timeout) continue;
        if (accepted == net::IoResult::Stopped) break;
        if (accepted != net::IoResult::Ok) {
            std::fprintf(stderr, "[map] accept failed (socket error %d)\n", net::lastError());
            state.abort();
            break;
        }
        std::printf("[map] operator connected: %s\n", peer.c_str());

        auto next_map = net::Clock::now();
        mapproto::FrameHeader header{};
        size_t header_received = 0;
        while (state.running.load()) {
            // Requests first: a button press should not wait behind a map.
            const auto received = net::recvExact(client.get(), &header, sizeof(header),
                                                 net::Clock::now() + kPollTimeout, state.running,
                                                 header_received);
            if (received == net::IoResult::Closed || received == net::IoResult::Error) break;
            if (received == net::IoResult::Stopped) break;
            if (received == net::IoResult::Ok) {
                if (!handleRequest(client, header, state)) break;
                header_received = 0;
            }

            if (net::Clock::now() < next_map) continue;
            next_map = net::Clock::now() + kMapPeriod;

            const auto snapshot = state.map.snapshot();
            if (!snapshot) continue;  // SLAM has not produced a map yet.
            const std::vector<uint8_t> bytes =
                buildFrame(*snapshot, state.mode.load(), state.plan.get(), options.lidar.enforce ?
                    state.obstacles.stopZones(options.lidar.footprint, options.lidar.zone,
                        std::chrono::milliseconds(options.lidar.max_age_ms)) : mapproto::StopZones{});
            const auto sent =
                net::sendExact(client.get(), bytes.data(), bytes.size(),
                               net::Clock::now() + std::chrono::seconds(2), state.running);
            if (sent != net::IoResult::Ok) {
                if (sent == net::IoResult::Timeout)
                    std::fprintf(stderr, "[map] could not send a full map within 2 s\n");
                break;
            }
        }
        std::printf("[map] operator disconnected: %s%s\n", peer.c_str(),
                    state.mode.load() != ControlMode::Manual ? " (still driving itself)" : "");
    }
}
