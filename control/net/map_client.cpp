#include "map_client.h"

#include <chrono>
#include <cstring>

MapClient::MapClient(QObject* parent) : QObject(parent) { qRegisterMetaType<MapFrame>(); }

MapClient::~MapClient() { stop(); }

void MapClient::start(const QString& host, uint16_t port) {
    {
        std::lock_guard<std::mutex> lock(mtx_);
        host_ = host.toStdString();
        port_ = port;
    }
    if (running_.exchange(true)) return;
    thread_ = std::thread(&MapClient::loop, this);
}

void MapClient::stop() {
    running_.store(false);
    if (thread_.joinable()) thread_.join();
    conn_.close();
    connected_.store(false);
    std::lock_guard<std::mutex> lock(mtx_);
    inspection_cm_ = 0;
    stop_pending_ = false;
    goal_pending_ = false;
    reset_pending_ = false;
    measurement_pending_ = false;
}

void MapClient::requestStop() {
    std::lock_guard<std::mutex> lock(mtx_);
    stop_pending_ = true;
    goal_pending_ = false;
    inspection_cm_ = 0;
}

void MapClient::requestInspection(uint16_t distance_cm) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!connected_.load()) return;
    inspection_cm_ = distance_cm;
    goal_pending_ = false;
    stop_pending_ = false;
}

bool MapClient::sendInspection() {
    uint16_t cm;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        cm = inspection_cm_;
        inspection_cm_ = 0;
    }
    if (cm == 0) return true;
    const mapproto::FrameHeader header{mapproto::MSG_INSPECT, sizeof(cm)};
    uint8_t bytes[sizeof(header) + sizeof(cm)];
    std::memcpy(bytes, &header, sizeof(header));
    std::memcpy(bytes + sizeof(header), &cm, sizeof(cm));
    return conn_.sendAll(bytes, sizeof(bytes)) == TcpConnection::Result::Ok;
}

void MapClient::requestGoal(float x, float y) {
    std::lock_guard<std::mutex> lock(mtx_);
    goal_x_ = x;
    goal_y_ = y;
    goal_pending_ = true;
    stop_pending_ = false;
    inspection_cm_ = 0;
}

bool MapClient::sendStop() {
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!stop_pending_) return true;
        stop_pending_ = false;
    }
    const mapproto::FrameHeader header{mapproto::MSG_MODE, 1};
    uint8_t bytes[sizeof(header) + 1];
    std::memcpy(bytes, &header, sizeof(header));
    bytes[sizeof(header)] = mapproto::MODE_MANUAL;
    if (conn_.sendAll(bytes, sizeof(bytes)) == TcpConnection::Result::Ok) return true;
    std::lock_guard<std::mutex> lock(mtx_);
    if (!goal_pending_ && inspection_cm_ == 0) stop_pending_ = true;
    return false;
}

void MapClient::requestResetSlam() {
    std::lock_guard<std::mutex> lock(mtx_);
    reset_pending_ = true;
    // Everything queued behind it refers to the map being thrown away.
    goal_pending_ = false;
    stop_pending_ = false;
    measurement_pending_ = false;
    inspection_cm_ = 0;
}

bool MapClient::sendReset() {
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!reset_pending_) return true;
        reset_pending_ = false;
    }
    mapproto::FrameHeader header{mapproto::MSG_RESET, 0};
    // Dropped rather than re-armed if the socket died: see requestResetSlam().
    return conn_.sendAll(&header, sizeof(header)) == TcpConnection::Result::Ok;
}

bool MapClient::sendGoal() {
    mapproto::GoalBody body{};
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!goal_pending_) return true;
        body.x = goal_x_;
        body.y = goal_y_;
        goal_pending_ = false;
    }
    mapproto::FrameHeader header{mapproto::MSG_GOAL, sizeof(body)};
    uint8_t bytes[sizeof(header) + sizeof(body)];
    std::memcpy(bytes, &header, sizeof(header));
    std::memcpy(bytes + sizeof(header), &body, sizeof(body));
    // Dropped rather than re-armed: see requestGoal().
    return conn_.sendAll(bytes, sizeof(bytes)) == TcpConnection::Result::Ok;
}

void MapClient::sendPendingRequests() {
    // The reset first: it cancels the other two, and anything that slipped in
    // beside it belongs to the map about to be discarded.
    if (!sendReset()) return;
    if (!sendStop()) return;
    const auto percent = clearance_percent_.load();
    if (percent != sent_percent_) {
        const mapproto::FrameHeader header{mapproto::MSG_CLEARANCE, sizeof(percent)};
        if (conn_.sendAll(&header, sizeof(header)) != TcpConnection::Result::Ok ||
            conn_.sendAll(&percent, sizeof(percent)) != TcpConnection::Result::Ok) {
            conn_.close();
            return;
        }
        sent_percent_ = percent;
    }
    if (!sendInspection()) return;
    if (!sendMeasurement()) return;
    sendGoal();
}

void MapClient::requestMeasurement() {
    std::lock_guard<std::mutex> lock(mtx_);
    measurement_pending_ = connected_.load(); // never replay a sticker event after reconnect
}

bool MapClient::sendMeasurement() {
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!measurement_pending_) return true;
        measurement_pending_ = false;
    }
    const mapproto::FrameHeader header{mapproto::MSG_MEASURE, 0};
    return conn_.sendAll(&header, sizeof(header)) == TcpConnection::Result::Ok;
}

bool MapClient::readFrame() {
    mapproto::FrameHeader header{};
    const auto got = conn_.recvAll(&header, sizeof(header));
    if (got == TcpConnection::Result::Timeout) return true;  // nothing yet
    if (got != TcpConnection::Result::Ok) return false;

    if (header.type != mapproto::MSG_MAP || header.length < sizeof(mapproto::MapHeader))
        return false;

    mapproto::MapHeader map{};
    if (conn_.recvAll(&map, sizeof(map)) != TcpConnection::Result::Ok) return false;

    // Sanity before allocating: a corrupt length must not turn into a huge
    // allocation, and a grid that is not the size we expect cannot be painted.
    const size_t expected_cells = static_cast<size_t>(map.cells) * map.cells;
    const size_t declared = static_cast<size_t>(map.runs) * sizeof(mapproto::CellRun) +
                            static_cast<size_t>(map.path_points) * sizeof(mapproto::PathPoint);
    if (map.cells == 0 || map.cells > 2048 || map.runs == 0 || map.runs > expected_cells ||
        map.path_points > mapproto::MAX_PATH_POINTS || declared != header.length - sizeof(map))
        return false;

    std::vector<mapproto::CellRun> runs(map.runs);
    if (conn_.recvAll(runs.data(), map.runs * sizeof(mapproto::CellRun)) !=
        TcpConnection::Result::Ok)
        return false;

    MapFrame view;
    if (map.path_points > 0) {
        view.path.resize(map.path_points);
        if (conn_.recvAll(view.path.data(),
                          map.path_points * sizeof(mapproto::PathPoint)) !=
            TcpConnection::Result::Ok)
            return false;
    }

    if (!mapproto::decodeRuns(runs, expected_cells, view.cells)) return false;
    view.zones = map.zones;
    view.size = map.cells;
    view.resolution = map.resolution;
    view.pose_x = map.pose_x;
    view.pose_y = map.pose_y;
    view.pose_theta = map.pose_theta;
    view.match_score = map.match_score;
    view.mode = map.mode;
    view.have_goal = map.have_goal != 0;
    view.goal_x = map.goal_x;
    view.goal_y = map.goal_y;
    emit mapReceived(view);  // connected as QueuedConnection
    return true;
}

void MapClient::loop() {
    auto next_attempt = std::chrono::steady_clock::now();
    while (running_.load()) {
        if (!conn_.connected()) {
            if (connected_.exchange(false)) {
                {
                    std::lock_guard<std::mutex> lock(mtx_);
                    inspection_cm_ = 0;
                    goal_pending_ = false;
                    reset_pending_ = false;
                    measurement_pending_ = false;
                }
                emit statusChanged(false);
            }
            if (std::chrono::steady_clock::now() < next_attempt) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
            next_attempt = std::chrono::steady_clock::now() + std::chrono::milliseconds(kRetryMs);

            std::string host;
            uint16_t port = 0;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                host = host_;
                port = port_;
            }
            if (host.empty() || port == 0) continue;
            if (conn_.connectTo(host, port, kConnectTimeoutMs)) {
                sent_percent_ = 0;
                connected_.store(true);
                emit statusChanged(true);
            }
            continue;
        }

        sendPendingRequests();
        if (!readFrame()) conn_.close();
    }
}
