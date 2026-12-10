#pragma once
#include <QMetaType>
#include <QObject>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../../common/map_protocol.h"
#include "tcp_connection.h"

// One decoded map, ready to paint. Cells are row-major, `size` per side, with
// the grid origin at its centre -- the same layout the robot sends.
struct MapFrame {
    std::vector<uint8_t> cells;
    mapproto::StopZones zones{};
    int size = 0;
    float resolution = 0.05f;
    float pose_x = 0.0f;
    float pose_y = 0.0f;
    float pose_theta = 0.0f;
    float match_score = 0.0f;
    // What the robot is doing, not what was last asked of it.
    uint8_t mode = mapproto::MODE_MANUAL;
    // Where autonomy is heading and the route it means to take. Drawn so the
    // operator can see why the robot is turning away from its goal to get round
    // a wall, instead of concluding it has lost the plot.
    bool have_goal = false;
    float goal_x = 0.0f;
    float goal_y = 0.0f;
    std::vector<mapproto::PathPoint> path;
};

// The autonomy link: receives maps, sends mode and goal requests.
//
// Its own connection on its own port, deliberately separate from the command
// and telemetry links: if this one drops, or the robot was built without it,
// teleoperation carries on untouched. Reconnects on its own like
// ConnectionManager does, so the operator can start the robot and the laptop in
// either order.
class MapClient : public QObject {
    Q_OBJECT

public:
    explicit MapClient(QObject* parent = nullptr);
    ~MapClient() override;

    void start(const QString& host, uint16_t port);
    void stop();

    // Starts are one-shot. An explicitly requested cancellation may be retried.
    void requestStop();
    void setClearancePercent(int percent) { clearance_percent_.store(percent); }
    void requestInspection(uint16_t distance_cm);

    // Request a point in map-frame metres, valid for the current connection.
    void requestGoal(float x, float y);

    // Throw the map away and start mapping from where the robot is standing.
    //
    // Not re-sent on reconnect, for the same reason a goal is not: it is a thing
    // the operator did at a moment, looking at a map that is gone by the time
    // the link comes back. Re-firing it would wipe whatever was mapped since.
    void requestResetSlam();
    void requestMeasurement();

signals:
    void mapReceived(MapFrame map);
    void statusChanged(bool connected);

private:
    static constexpr int kRetryMs = 1500;
    static constexpr int kConnectTimeoutMs = 700;

    void loop();
    bool readFrame();
    void sendPendingRequests();
    bool sendStop();
    bool sendGoal();
    bool sendReset();
    bool sendMeasurement();
    bool sendInspection();

    TcpConnection conn_;

    std::mutex mtx_;
    std::string host_;
    uint16_t port_ = 0;
    std::atomic<uint16_t> clearance_percent_{100};
    uint16_t sent_percent_ = 0; // network thread only
    bool stop_pending_ = false;
    bool goal_pending_ = false;
    bool reset_pending_ = false;
    bool measurement_pending_ = false;
    uint16_t inspection_cm_ = 0;
    float goal_x_ = 0.0f;
    float goal_y_ = 0.0f;

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::thread thread_;
};

Q_DECLARE_METATYPE(MapFrame)
