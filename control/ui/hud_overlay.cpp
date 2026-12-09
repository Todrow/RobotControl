#include "hud_overlay.h"

#include <QPainter>
#include <cmath>

namespace {
constexpr int kWidth = 232;
constexpr int kHeight = 170;
constexpr int kRowHeight = 22;

QColor qualityColor(int percent) {
    if (percent < 0) return QColor(150, 150, 155);
    if (percent >= 85) return QColor(80, 200, 120);
    if (percent >= 50) return QColor(220, 180, 70);
    return QColor(200, 70, 70);
}
}  // namespace

HudOverlay::HudOverlay(QWidget* parent) : QWidget(parent) {
    setFixedSize(kWidth, kHeight);
    setAttribute(Qt::WA_TransparentForMouseEvents);
    setFocusPolicy(Qt::NoFocus);
}

void HudOverlay::setTelemetry(float cpu_temp, float battery_level) {
    has_telemetry_ = true;
    cpu_temp_ = cpu_temp;
    battery_level_ = battery_level;
    update();
}

void HudOverlay::clearTelemetry() {
    if (!has_telemetry_) return;
    has_telemetry_ = false;
    update();
}

void HudOverlay::setLinkStatus(bool command_up, bool telemetry_up) {
    command_up_ = command_up;
    telemetry_up_ = telemetry_up;
    update();
}

void HudOverlay::setLinkQuality(int percent) {
    if (percent == quality_) return;
    quality_ = percent;
    update();
}

void HudOverlay::setCodeStatus(CodeStatus status) {
    if (status == code_status_) return;
    code_status_ = status;
    update();
}

void HudOverlay::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(0, 0, 0));
    p.setBrush(QColor(24, 24, 26, 210));
    p.setPen(QColor(70, 70, 74));
    p.drawRoundedRect(QRectF(0.5, 0.5, width() - 1.0, height() - 1.0), 4, 4);
    p.setFont(QFont(QStringLiteral("Consolas"), 10));

    const QString dash = QStringLiteral("--");
    const auto row = [&](int index, const QString& label, const QString& value, const QColor& color) {
        const int y = 8 + index * kRowHeight;
        p.setPen(QColor(150, 150, 155));
        p.drawText(QRect(12, y, 90, kRowHeight - 2), Qt::AlignLeft | Qt::AlignVCenter, label);
        p.setPen(color);
        p.drawText(QRect(102, y, kWidth - 114, kRowHeight - 2), Qt::AlignRight | Qt::AlignVCenter,
                   value);
    };

    const QColor white(228, 228, 232);
    row(0, QStringLiteral("Процессор"),
        has_telemetry_ && std::isfinite(cpu_temp_)
            ? QStringLiteral("%1 °С").arg(cpu_temp_, 0, 'f', 1) : dash, white);
    row(1, QStringLiteral("Батарея"),
        has_telemetry_ && std::isfinite(battery_level_)
            ? QString::asprintf("%.0f %%", battery_level_) : dash, white);
    row(2, QStringLiteral("Качество"),
        quality_ >= 0 ? QString::asprintf("%d %%", quality_) : dash, qualityColor(quality_));

    // link row: one dot per channel
    const int y = 8 + 3 * kRowHeight + 4;
    p.setPen(QColor(150, 150, 155));
    p.drawText(QRect(12, y, 90, kRowHeight - 2), Qt::AlignLeft | Qt::AlignVCenter,
               QStringLiteral("Связь"));
    const auto dot = [&](int x, bool up, const QString& label) {
        p.setBrush(up ? QColor(80, 200, 120) : QColor(200, 70, 70));
        p.setPen(Qt::NoPen);
        p.drawEllipse(QRectF(x, y + 6, 8, 8));
        p.setPen(QColor(180, 180, 185));
        p.drawText(QRect(x + 11, y, 65, kRowHeight - 2), Qt::AlignLeft | Qt::AlignVCenter, label);
    };
    dot(62, command_up_, QStringLiteral("Команды"));
    dot(138, telemetry_up_, QStringLiteral("Данные"));

    QString code_text = QStringLiteral("Код —");
    QString code_detail;
    QColor code_color(150, 150, 155);
    switch (code_status_) {
    case CodeStatus::Current:
        code_text = QStringLiteral("Код актуален");
        code_color = QColor(80, 200, 120);
        break;
    case CodeStatus::BuildFailed:
        code_text = QStringLiteral("Код неактуален");
        code_detail = QStringLiteral("Сборка упала · старая версия");
        code_color = QColor(230, 110, 110);
        break;
    case CodeStatus::FetchFailed:
        code_text = QStringLiteral("Версия не проверена");
        code_detail = QStringLiteral("Не удалось получить код из Git");
        code_color = QColor(220, 180, 70);
        break;
    case CodeStatus::Checking:
        code_text = QStringLiteral("Проверка обновления…");
        break;
    case CodeStatus::Disabled:
        code_text = QStringLiteral("Автообновление выключено");
        break;
    case CodeStatus::Unknown:
        code_text = QStringLiteral("Статус версии недоступен");
        break;
    case CodeStatus::Offline:
        break;
    }
    p.setPen(code_color);
    p.drawText(QRect(12, 100, kWidth - 24, 20), Qt::AlignLeft | Qt::AlignVCenter, code_text);
    p.setFont(QFont(QStringLiteral("Consolas"), 8));
    p.drawText(QRect(12, 120, kWidth - 24, 18), Qt::AlignLeft | Qt::AlignVCenter, code_detail);

    p.setPen(QColor(110, 110, 115));
    p.setFont(QFont(QStringLiteral("Consolas"), 8));
    p.drawText(QRect(12, kHeight - 22, kWidth - 24, 18), Qt::AlignLeft | Qt::AlignVCenter,
               QStringLiteral("ЛКМ мышь · Esc отпустить · Shift быстрее"));
}
