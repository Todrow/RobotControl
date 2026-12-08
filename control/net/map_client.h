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

    // Start one inspection or cancel autonomy. Starts are never replayed after
    // a connection loss; cancellation may be retried safely.
    void requestExplore(bool enabled);

    // Ask the robot to drive to one point on the map, in map-frame metres.
    //
    // Unlike the mode request this is NOT re-sent on reconnect. A mode is a
    // standing wish; a tap is a thing the operator did at a moment, against a
    // map that has moved on since. Re-firing it after the link came back would
    // send the robot off to a place chosen minutes ago.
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
    bool sendMode();
    bool sendGoal();
    bool sendReset();
    bool sendMeasurement();

    TcpConnection conn_;

    std::mutex mtx_;
    std::string host_;
    uint16_t port_ = 0;
    bool want_explore_ = false;
    bool mode_pending_ = false;
    bool goal_pending_ = false;
    bool reset_pending_ = false;
    bool measurement_pending_ = false;
    float goal_x_ = 0.0f;
    float goal_y_ = 0.0f;

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::thread thread_;
};

Q_DECLARE_METATYPE(MapFrame)
