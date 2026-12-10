#pragma once
#include <QPointF>
#include <QRect>
#include <QWidget>

#include "../net/map_client.h"

// The SLAM map, drawn over the video, and the place the operator picks where the
// robot should go.
//
// Shows only what the robot actually knows: unknown space stays clear and is
// never filled in as floor. That distinction is the whole point of the display
// -- the operator has to be able to tell "there is nothing there" from "nobody
// has looked there yet", because the second one is where the robot is going
// next, and it is also the only kind of place worth tapping.
//
// It covers the whole video area and lets the picture through, rather than
// sitting in a corner. A map you have to aim at is a map you cannot tap
// accurately, and the video underneath is what tells the operator whether the
// floor the map calls free is the floor they meant.
class MapView : public QWidget {
    Q_OBJECT

public:
    explicit MapView(QWidget* parent = nullptr);

    void setMap(const MapFrame& frame);
    void clearMap();
    void setCompact(bool compact) { compact_ = compact; update(); }
    void setLinkStatus(bool connected);

    // A tap the operator has made but the robot has not confirmed yet. Drawn
    // differently from the robot own goal, so a request that never arrived
    // cannot be mistaken for one being driven to.
    void setPendingGoal(float x, float y);
    void clearPendingGoal();

signals:
    // Somewhere to drive to, in map-frame metres.
    void goalPicked(float x, float y);
    // Right click: forget the goal and hand the robot back.
    void goalCleared();
    // Any click at all. The window uses it to put keyboard focus back on the
    // video widget: this one is a native window, so clicking it takes focus at
    // the operating system level whatever Qt focus policy says, and the driving
    // keys would stop working.
    void clicked();

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;

private:
    // Metres of map shown across the widget. Wide enough to see where the robot
    // has been, tight enough that a doorway is still a visible gap.
    static constexpr float kViewMetres = 12.0f;

    // Where the grid lands on screen. Worked out once and used by both painting
    // and hit-testing, so a tap resolves to the cell it looked like it was on.
    struct Placement {
        bool valid = false;
        QRect canvas;
        float cell_pixels = 0.0f;
        QPointF origin;   // top-left corner of the drawn grid
        float span = 0.0f;  // side of the drawn grid, in pixels
    };

    Placement placement() const;
    QPointF worldToWidget(const Placement& at, float x, float y) const;
    bool widgetToWorld(const Placement& at, const QPointF& point, float& x, float& y) const;

    bool compact_ = true;
    MapFrame map_;
    bool have_map_ = false;
    bool connected_ = false;
    bool pending_goal_ = false;
    float pending_x_ = 0.0f;
    float pending_y_ = 0.0f;
};
