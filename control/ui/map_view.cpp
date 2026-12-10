#include "map_view.h"

#include <QImage>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <QtMath>

#include <cmath>

namespace {

// Deliberately three flat tones, not a gradient: the operator is reading
// topology (where can I go, where have I not been), not probabilities.
//
// The alphas are the substantive part. Unknown is fully transparent, so the
// video shows through exactly where the robot knows nothing -- which is where
// the operator most needs to look before tapping. Floor is a wash and walls are
// nearly solid, so the shape of the room reads at a glance without hiding the
// picture behind it.
const QColor kUnknown(0, 0, 0, 0);
const QColor kFree(58, 74, 92, 150);
const QColor kOccupied(206, 214, 226, 240);
const QColor kRobot(255, 186, 60);
const QColor kPath(120, 220, 255, 220);
const QColor kGoal(120, 255, 170);
const QColor kPending(255, 210, 90);

// A veil over the video, not a curtain: enough to stop the map colours being
// lost against a bright picture, light enough that the picture is still there.
const QColor kVeil(12, 12, 16, 95);

constexpr int kPadding = 10;
constexpr int kTitleHeight = 18;

QString modeCaption(uint8_t mode) {
    switch (mode) {
        case mapproto::MODE_EXPLORE: return QStringLiteral("Карта · осмотр зоны");
        case mapproto::MODE_GOTO: return QStringLiteral("Карта · движение к точке");
        case mapproto::MODE_RETURN: return QStringLiteral("Карта · возврат в зону связи");
        default: return QStringLiteral("Карта · щелчок задаёт цель");
    }
}

}  // namespace

MapView::MapView(QWidget* parent) : QWidget(parent) {
    // Clicks yes, keyboard no. The driving keys belong to the video widget, and
    // a map that took focus would swallow them the moment the operator picked a
    // destination.
    setFocusPolicy(Qt::NoFocus);
    setMouseTracking(false);
}

void MapView::setMap(const MapFrame& frame) {
    map_ = frame;
    have_map_ = frame.size > 0 && !frame.cells.empty();
    // The robot has taken the tap and says so; stop drawing it as outstanding.
    if (pending_goal_ && frame.mode == mapproto::MODE_GOTO && frame.have_goal)
        pending_goal_ = false;
    update();
}

void MapView::clearMap() {
    have_map_ = false;
    update();
}

void MapView::setLinkStatus(bool connected) {
    connected_ = connected;
    update();
}

void MapView::setPendingGoal(float x, float y) {
    pending_goal_ = true;
    pending_x_ = x;
    pending_y_ = y;
    update();
}

void MapView::clearPendingGoal() {
    if (!pending_goal_) return;
    pending_goal_ = false;
    update();
}

MapView::Placement MapView::placement() const {
    Placement at;
    if (!have_map_ || map_.size <= 0 || map_.resolution <= 0.0f) return at;

    at.canvas = rect().adjusted(kPadding, kPadding + kTitleHeight, -kPadding, -kPadding);
    if (at.canvas.width() <= 0 || at.canvas.height() <= 0) return at;

    // Keep the robot centred and show a fixed span of metres, so the scale on
    // screen never changes under the operator as the map grows.
    const float pixels_per_metre =
        static_cast<float>(std::min(at.canvas.width(), at.canvas.height())) / (compact_ ? 2.4f : kViewMetres);
    at.cell_pixels = pixels_per_metre * map_.resolution;
    at.span = static_cast<float>(map_.size) * at.cell_pixels;

    const float centre = static_cast<float>(map_.size) / 2.0f;
    const float robot_px = (map_.pose_x / map_.resolution + centre) * at.cell_pixels;
    const float robot_py = (map_.pose_y / map_.resolution + centre) * at.cell_pixels;
    at.origin = QPointF(at.canvas.center().x() - robot_px,
                        at.canvas.center().y() - (at.span - robot_py));
    at.valid = true;
    return at;
}

QPointF MapView::worldToWidget(const Placement& at, float x, float y) const {
    const float centre = static_cast<float>(map_.size) / 2.0f;
    // The grid +y is up in world terms but screen y runs down, hence the span
    // minus. Getting this backwards mirrors the map and makes every left turn
    // look like a right one.
    return QPointF(at.origin.x() + (x / map_.resolution + centre) * at.cell_pixels,
                   at.origin.y() + at.span - (y / map_.resolution + centre) * at.cell_pixels);
}

bool MapView::widgetToWorld(const Placement& at, const QPointF& point, float& x, float& y) const {
    if (!at.valid || at.cell_pixels <= 0.0f) return false;
    if (!at.canvas.contains(point.toPoint())) return false;
    const float centre = static_cast<float>(map_.size) / 2.0f;
    x = (static_cast<float>(point.x() - at.origin.x()) / at.cell_pixels - centre) *
        map_.resolution;
    y = (static_cast<float>(at.origin.y() + at.span - point.y()) / at.cell_pixels - centre) *
        map_.resolution;
    return true;
}

void MapView::mousePressEvent(QMouseEvent* event) {
    emit clicked();
    if (compact_) return;

    if (event->button() == Qt::RightButton) {
        clearPendingGoal();
        emit goalCleared();
        return;
    }
    if (event->button() != Qt::LeftButton) {
        QWidget::mousePressEvent(event);
        return;
    }

    const Placement at = placement();
    float x = 0.0f;
    float y = 0.0f;
    if (!widgetToWorld(at, QPointF(event->pos()), x, y)) return;
    setPendingGoal(x, y);
    emit goalPicked(x, y);
}

void MapView::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    painter.fillRect(rect(), compact_ ? QColor(20, 23, 29, 240) : kVeil);

    // Top RIGHT, not top left: at full size the connect bar sits over the top
    // left corner, and a caption underneath it would be unreadable.
    painter.setPen(QColor(190, 190, 200));
    painter.drawText(QRect(kPadding, 4, width() - 2 * kPadding, kTitleHeight - 2),
                     Qt::AlignRight, compact_ ? QStringLiteral("Мини-карта") : modeCaption(map_.mode));

    if (!connected_ || !have_map_) {
        painter.setPen(QColor(150, 150, 160));
        painter.drawText(rect(), Qt::AlignCenter,
                         connected_ ? QStringLiteral("Ожидание первой карты")
                                    : QStringLiteral("Нет связи с картой"));
        return;
    }

    const Placement at = placement();
    if (!at.valid) return;

    // Build the whole grid as an image and let Qt scale it. Drawing 160 000
    // rectangles by hand would stall the GUI thread on every frame.
    QImage image(map_.size, map_.size, QImage::Format_ARGB32);
    for (int cy = 0; cy < map_.size; ++cy) {
        // The grid +y is up in world terms, but an image +y runs down, so rows
        // are filled bottom-up.
        uint32_t* row = reinterpret_cast<uint32_t*>(image.scanLine(map_.size - 1 - cy));
        for (int cx = 0; cx < map_.size; ++cx) {
            const uint8_t value = map_.cells[static_cast<size_t>(cy) * map_.size + cx];
            const QColor& colour = value == mapproto::CELL_OCCUPIED ? kOccupied
                                   : value == mapproto::CELL_FREE   ? kFree
                                                                    : kUnknown;
            row[cx] = colour.rgba();
        }
    }

    painter.save();
    painter.setClipRect(at.canvas);
    painter.drawImage(QRectF(at.origin, QSizeF(at.span, at.span)), image);

    // The route, then the goal on top of it: the operator reads the line to see
    // why the robot is heading somewhere other than straight at the target.
    if (map_.path.size() > 1) {
        QPolygonF line;
        line.reserve(static_cast<int>(map_.path.size()));
        for (const mapproto::PathPoint& point : map_.path)
            line << worldToWidget(at, point.x, point.y);
        painter.setPen(QPen(kPath, 2.0));
        painter.drawPolyline(line);
    }

    const auto marker = [&](const QPointF& centre, const QColor& colour, Qt::PenStyle style) {
        painter.setPen(QPen(colour, 2.0, style));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(centre, 7.0, 7.0);
        painter.setPen(QPen(colour, 2.0));
        painter.drawLine(centre + QPointF(-10, 0), centre + QPointF(10, 0));
        painter.drawLine(centre + QPointF(0, -10), centre + QPointF(0, 10));
    };

    if (map_.have_goal)
        marker(worldToWidget(at, map_.goal_x, map_.goal_y), kGoal, Qt::SolidLine);
    if (pending_goal_)
        marker(worldToWidget(at, pending_x_, pending_y_), kPending, Qt::DashLine);

    // The robot: a triangle, because a dot would not show which way it faces,
    // and heading is what tells the operator whether it is about to turn away.
    const QPointF here = at.canvas.center();
    const float heading = -map_.pose_theta;  // screen y runs the other way
    if (compact_ && map_.zones.turn_radius_m > 0) {
        const auto& z = map_.zones;
        const float px = at.cell_pixels / map_.resolution;
        painter.save();
        painter.translate(here);
        painter.rotate(qRadiansToDegrees(heading));
        const QRectF swept(-(z.back_m + z.back_brake_m + z.margin_m) * px,
                           -(z.half_width_m + z.margin_m) * px,
                           (z.front_m + z.back_m + z.front_brake_m + z.back_brake_m + 2*z.margin_m) * px,
                           2*(z.half_width_m + z.margin_m) * px);
        painter.setBrush(QColor(246, 94, 86, 45));
        painter.setPen(QPen(QColor(255, 108, 95), 1.5));
        painter.drawRoundedRect(swept, z.margin_m * px, z.margin_m * px);
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(248, 194, 79), 1.5, Qt::DashLine));
        painter.drawEllipse(QPointF(), z.turn_radius_m * px, z.turn_radius_m * px);
        painter.restore();
    }
    QPainterPath robot;
    const float nose = compact_ ? 5.0f : 11.0f;
    const float tail = compact_ ? 3.5f : 7.0f;
    robot.moveTo(here.x() + nose * std::cos(heading), here.y() + nose * std::sin(heading));
    robot.lineTo(here.x() + tail * std::cos(heading + 2.4f),
                 here.y() + tail * std::sin(heading + 2.4f));
    robot.lineTo(here.x() + tail * std::cos(heading - 2.4f),
                 here.y() + tail * std::sin(heading - 2.4f));
    robot.closeSubpath();
    painter.fillPath(robot, kRobot);
    painter.restore();

    // A low score means SLAM has lost track: the map may be wrong from here on,
    // and the operator needs to know that before believing what they see -- or
    // before tapping a point on it.
    if (compact_) {
        painter.setPen(QColor(225, 228, 230));
        painter.drawText(rect().adjusted(3, 0, -3, -3), Qt::AlignBottom | Qt::AlignHCenter,
            map_.zones.turn_radius_m > 0 ? QStringLiteral("━ ход    ┄ поворот") : QStringLiteral("Нет зон лидара"));
    }
    if (map_.match_score < 0.30f) {
        painter.setPen(QColor(255, 120, 120));
        painter.drawText(QRect(kPadding, 4, width() - 2 * kPadding, kTitleHeight - 2),
                         Qt::AlignLeft,
                         QStringLiteral("Положение потеряно (%1)").arg(map_.match_score, 0, 'f', 2));
    }
}
