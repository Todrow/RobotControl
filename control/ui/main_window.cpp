#include "main_window.h"

#include <QCursor>
#include <QCloseEvent>
#include <QDial>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPushButton>
#include <QSpinBox>
#include <QSlider>
#include <QLocale>
#include <QTcpSocket>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <QDateTime>
#include <QDir>
#include <QStandardPaths>
#include <QTextStream>
#include <QShortcut>

#include "hud_overlay.h"
#include "log_dialog.h"
#include "map_view.h"
#include "yaw_indicator.h"

namespace {
constexpr int kTelemetryStaleMs = 1000;
constexpr int kQualityWindowMs = 2000;
constexpr int kMargin = 12;
constexpr quint16 kCodeStatusPort = 5006;  // robotcontrol-status.socket
constexpr int kCodeStatusPeriodMs = 5000;
constexpr int kCodeStatusTimeoutMs = 1500;

const char* kPanelStyle =
    "QWidget { background: rgba(20,20,22,235); color: #e4e4e8; }"
    "QLineEdit, QSpinBox { background: #2a2a2e; border: 1px solid #45454a;"
    " padding: 3px 5px; color: #e4e4e8; }"
    "QPushButton { background: #33333a; border: 1px solid #55555c; padding: 4px 14px; }"
    "QPushButton:hover { background: #3d3d45; }"
    "QLabel { color: #9a9aa0; }";

// Qt::Key follows the keyboard layout, so on a Cyrillic layout W arrives as a
// Cyrillic key and WASD would silently stop working. Virtual-key codes do not.
int virtualKey(const QKeyEvent* event) {
    if (event->nativeVirtualKey()) return static_cast<int>(event->nativeVirtualKey());
    switch (event->key()) {  // synthetic events carry no native code
        case Qt::Key_W: return vkey::W;
        case Qt::Key_A: return vkey::A;
        case Qt::Key_S: return vkey::S;
        case Qt::Key_D: return vkey::D;
        case Qt::Key_Up: return vkey::Up;
        case Qt::Key_Down: return vkey::Down;
        case Qt::Key_Left: return vkey::Left;
        case Qt::Key_Right: return vkey::Right;
        default: return 0;
    }
}
}  // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), input_(slot_), conn_(slot_, this), video_(this) {
    setWindowTitle(QStringLiteral("Пульт управления роботом"));
    uptime_.start();

    video_widget_ = new QWidget(this);
    video_widget_->setAttribute(Qt::WA_NativeWindow);
    video_widget_->setStyleSheet(QStringLiteral("background: #000;"));
    video_widget_->setFocusPolicy(Qt::StrongFocus);
    video_widget_->setMouseTracking(true);
    video_widget_->installEventFilter(this);
    setCentralWidget(video_widget_);

    // The overlays are siblings of the video widget, not its children: the video
    // sink puts its own child window inside that widget and would cover them.
    buildConnectBar();
    buildPowerPanel();
    hud_ = new HudOverlay(this);
    hud_->setAttribute(Qt::WA_NativeWindow);
    hud_->show();
    yaw_view_ = new YawIndicator(this);
    yaw_view_->setAttribute(Qt::WA_NativeWindow);
    yaw_view_->setDesiredYaw(slot_.get().camera.yaw);
    yaw_view_->show();
    map_view_ = new MapView(this);
    map_view_->setAttribute(Qt::WA_NativeWindow);
    map_view_->show();
    connect(map_view_, &MapView::goalPicked, this, &MainWindow::onGoalPicked);
    connect(map_view_, &MapView::goalCleared, this, &MainWindow::onGoalCleared);
    // The map is a native window, so clicking it takes keyboard focus at the
    // operating system level regardless of Qt focus policy. Handing focus
    // straight back is what keeps the driving keys alive while the operator
    // picks destinations.
    connect(map_view_, &MapView::clicked, this, [this] { video_widget_->setFocus(); });

    connect(&conn_, &ConnectionManager::commandStatusChanged, this, &MainWindow::onCommandStatus,
            Qt::QueuedConnection);
    connect(&conn_, &ConnectionManager::telemetryStatusChanged, this,
            &MainWindow::onTelemetryStatus, Qt::QueuedConnection);
    connect(conn_.telemetry(), &TelemetryReceiver::telemetryReceived, this,
            &MainWindow::onTelemetry, Qt::QueuedConnection);
    connect(&map_client_, &MapClient::mapReceived, this, &MainWindow::onMapFrame,
            Qt::QueuedConnection);
    connect(&map_client_, &MapClient::statusChanged, this, &MainWindow::onMapStatus,
            Qt::QueuedConnection);

    code_socket_ = new QTcpSocket(this);
    code_socket_->setReadBufferSize(64);
    code_timeout_ = new QTimer(this);
    code_timeout_->setSingleShot(true);
    connect(code_timeout_, &QTimer::timeout, this, &MainWindow::finishCodeStatus);
    connect(code_socket_, &QTcpSocket::readyRead, this, [this] {
        if (code_socket_->canReadLine()) finishCodeStatus();
    });
    connect(code_socket_, &QTcpSocket::errorOccurred, this, [this] {
        if (code_timeout_->isActive()) finishCodeStatus();
    });

    tick_timer_ = new QTimer(this);
    connect(tick_timer_, &QTimer::timeout, this, &MainWindow::tick);
    tick_timer_->start(250);

    resize(1280, 720);
    auto* measure = new QShortcut(QKeySequence(QStringLiteral("Ctrl+M")), this);
    connect(measure, &QShortcut::activated, this, [this] {
        input_.releaseKeys();
        map_client_.requestStop();
        map_client_.requestMeasurement();
    });

    if (qEnvironmentVariableIntValue("ROBOT_VIEW_ON_START") == 1) {
        QTimer::singleShot(0, this, [this] {
            map_button_->setChecked(true);
            onMapToggled();
            onConnectClicked();
        });
    }
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (conn_.running()) onConnectClicked();
    QMainWindow::closeEvent(event);
}

MainWindow::~MainWindow() {
    conn_.stop();
    video_.stop();
    map_client_.stop();
}

void MainWindow::buildConnectBar() {
    bar_ = new QWidget(this);
    bar_->setAttribute(Qt::WA_NativeWindow);
    bar_->setStyleSheet(QString::fromLatin1(kPanelStyle));

    host_edit_ = new QLineEdit(qEnvironmentVariable("ROBOT_HOST", QStringLiteral("127.0.0.1")), bar_);
    host_edit_->setFixedWidth(110);

    const auto makePort = [this](int value) {
        auto* box = new QSpinBox(bar_);
        box->setRange(1, 65535);
        box->setValue(value);
        box->setFixedWidth(64);
        box->setButtonSymbols(QAbstractSpinBox::NoButtons);
        return box;
    };
    command_port_ = makePort(proto::COMMAND_PORT);
    telemetry_port_ = makePort(proto::TELEMETRY_PORT);
    video_port_ = makePort(proto::VIDEO_PORT);

    map_port_ = makePort(mapproto::MAP_PORT);

    connect_button_ = new QPushButton(QStringLiteral("Подключиться"), bar_);
    connect(connect_button_, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
    inspection_button_ = new QPushButton(QStringLiteral("Осмотр зоны"), bar_);
    inspection_button_->setEnabled(false);
    connect(inspection_button_, &QPushButton::clicked, this, &MainWindow::onInspectionClicked);
    link_test_button_ = new QPushButton(QStringLiteral("Потеря связи"), bar_);
    link_test_button_->setEnabled(false);
    link_test_button_->setToolTip(QStringLiteral(
        "Приостановить командный канал. По карте можно следить за возвратом."));
    connect(link_test_button_, &QPushButton::clicked, this, &MainWindow::onLinkTestClicked);
    map_button_ = new QPushButton(QStringLiteral("Карта"), bar_);
    map_button_->setCheckable(true);
    connect(map_button_, &QPushButton::clicked, this, &MainWindow::onMapToggled);
    reset_button_ = new QPushButton(QStringLiteral("Сброс карты"), bar_);
    reset_button_->setEnabled(false);
    connect(reset_button_, &QPushButton::clicked, this, &MainWindow::onResetSlamClicked);
    // Robot log viewer: its own window and its own short connection per refresh.
    auto* logs_button = new QPushButton(QStringLiteral("Журналы"), bar_);
    connect(logs_button, &QPushButton::clicked, this, [this] {
        auto* dialog = new LogDialog(host_edit_->text().trimmed(), this);
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        dialog->show();
    });

    // Marker highlighting in the video: yellow boxes around white tape, magenta
    // boxes around yellow squares. Done on this laptop only.
    tape_button_ = new QPushButton(QStringLiteral("Marks"), bar_);
    tape_button_->setCheckable(true);
    tape_button_->setChecked(video_.tapeDetection());
    tape_button_->setToolTip(QStringLiteral("Highlight white tape (yellow) and yellow squares (magenta)"));
    connect(tape_button_, &QPushButton::toggled, this, [this](bool on) {
        video_.setTapeDetection(on);
        video_widget_->setFocus();  // keep the keys driving the robot
    });

    auto* layout = new QHBoxLayout(bar_);
    layout->setContentsMargins(10, 6, 10, 6);
    layout->setSpacing(6);
    layout->addWidget(new QLabel(QStringLiteral("IP"), bar_));
    layout->addWidget(host_edit_);
    layout->addWidget(new QLabel(QStringLiteral("Команды"), bar_));
    layout->addWidget(command_port_);
    layout->addWidget(new QLabel(QStringLiteral("Телеметрия"), bar_));
    layout->addWidget(telemetry_port_);
    layout->addWidget(new QLabel(QStringLiteral("Видео"), bar_));
    layout->addWidget(video_port_);
    layout->addWidget(new QLabel(QStringLiteral("Карта"), bar_));
    layout->addWidget(map_port_);
    layout->addWidget(connect_button_);
    layout->addWidget(inspection_button_);
    layout->addWidget(link_test_button_);
    layout->addWidget(map_button_);
    layout->addWidget(reset_button_);
    layout->addWidget(logs_button);
    layout->addWidget(tape_button_);
    bar_->adjustSize();
    bar_->show();
}

void MainWindow::buildPowerPanel() {
    power_panel_ = new QWidget(this);
    power_panel_->setAttribute(Qt::WA_NativeWindow);
    power_panel_->setStyleSheet(QString::fromLatin1(kPanelStyle));

    auto* caption = new QLabel(QStringLiteral("Мощность"), power_panel_);
    caption->setAlignment(Qt::AlignCenter);

    power_dial_ = new QDial(power_panel_);
    power_dial_->setRange(0, 100);  // percent on screen, 0.0..1.0 in the protocol
    power_dial_->setValue(static_cast<int>(input_.power() * 100.0f + 0.5f));
    power_dial_->setNotchesVisible(true);
    power_dial_->setFixedSize(84, 84);
    // Never take focus, or the arrow keys would turn the dial instead of driving.
    power_dial_->setFocusPolicy(Qt::NoFocus);
    connect(power_dial_, &QDial::valueChanged, this, &MainWindow::onPowerChanged);

    power_label_ = new QLabel(power_panel_);
    power_label_->setAlignment(Qt::AlignCenter);
    power_label_->setStyleSheet(QStringLiteral("QLabel { color: #e4e4e8; }"));

    auto* layout = new QVBoxLayout(power_panel_);
    layout->setContentsMargins(10, 8, 10, 8);
    layout->setSpacing(4);
    layout->addWidget(caption);
    layout->addWidget(power_dial_, 0, Qt::AlignHCenter);
    layout->addWidget(power_label_);
    auto* clearance_label = new QLabel(QStringLiteral("Зазор ×1,00"), power_panel_);
    clearance_label->setAlignment(Qt::AlignCenter);
    auto* clearance = new QSlider(Qt::Horizontal, power_panel_);
    clearance->setRange(mapproto::MIN_CLEARANCE_PERCENT, mapproto::MAX_CLEARANCE_PERCENT);
    clearance->setValue(100);
    clearance->setFocusPolicy(Qt::NoFocus);
    clearance->setToolTip(QStringLiteral("Коэффициент минимального зазора до стен"));
    connect(clearance, &QSlider::valueChanged, this, [this, clearance_label](int value) {
        map_client_.setClearancePercent(value);
        clearance_label->setText(QStringLiteral("Зазор ×%1").arg(QLocale().toString(value / 100.0, 'f', 2)));
    });
    layout->addWidget(clearance_label);
    layout->addWidget(clearance);
    power_panel_->adjustSize();
    power_panel_->show();

    onPowerChanged(power_dial_->value());
}

void MainWindow::onPowerChanged(int percent) {
    input_.setPower(percent / 100.0f);
    power_label_->setText(QString::asprintf("%d %%", percent));
}

void MainWindow::layoutOverlays() {
    if (!video_widget_) return;
    const QRect area = video_widget_->geometry();
    // The map first, so everything raised after it lands on top. It covers the
    // whole picture, and panels the operator still has to reach -- the connect
    // bar, the power dial, the HUD -- would otherwise be underneath it.
    if (map_view_) {
        if (map_button_->isChecked()) {
            map_view_->setGeometry(area);
        } else {
            const int side = std::clamp(area.height() / 3, 140, 240);
            map_view_->setGeometry(area.left() + kMargin, area.top() + bar_->height() + 2 * kMargin,
                                   side, side);
        }
        map_view_->raise();
        map_view_->update();
    }
    if (bar_) {
        bar_->move(area.left() + kMargin, area.top() + kMargin);
        bar_->raise();
    }
    if (power_panel_) {
        power_panel_->move(area.right() - power_panel_->width() - kMargin,
                           area.top() + (area.height() - power_panel_->height()) / 2);
        power_panel_->raise();
    }
    if (hud_) {
        hud_->move(area.left() + kMargin, area.bottom() - hud_->height() - kMargin);
        hud_->raise();
        hud_->update();
    }
    if (yaw_view_) {
        yaw_view_->move(area.right() - yaw_view_->width() - kMargin,
                        area.bottom() - yaw_view_->height() - kMargin);
        yaw_view_->raise();
        yaw_view_->update();
    }
}

// GstVideoOverlay's render rectangle is in native window pixels, but Qt reports
// widget sizes in logical ones. On a scaled display the two differ, and passing
// the logical size lays the picture out into a fraction of the window, leaving
// dead space along the right and bottom edges.
void MainWindow::updateVideoRect() {
    if (!video_widget_) return;
    const qreal dpr = video_widget_->devicePixelRatioF();
    video_.setRenderRect(qRound(video_widget_->width() * dpr),
                         qRound(video_widget_->height() * dpr));
}

void MainWindow::resizeEvent(QResizeEvent* event) {
    QMainWindow::resizeEvent(event);
    layoutOverlays();
    updateVideoRect();
}

void MainWindow::showEvent(QShowEvent* event) {
    QMainWindow::showEvent(event);
    layoutOverlays();  // without this the overlays sit unpositioned until the first resize
}

void MainWindow::updateMissionButtons() {
    if (reset_button_) reset_button_->setEnabled(map_link_up_);
    if (!inspection_button_) return;
    inspection_button_->setEnabled(map_link_up_ && (mode_ != mapproto::MODE_MANUAL ||
                                                (command_up_ && !conn_.commandMuted())));
    // The robot reports the active mode on the map channel.
    inspection_button_->setText(mode_ == mapproto::MODE_MANUAL ? QStringLiteral("Осмотр зоны")
                                                            : QStringLiteral("Стоп"));
    if (link_test_button_) {
        const bool muted = conn_.commandMuted();
        link_test_button_->setEnabled(conn_.running() && (muted || (command_up_ && map_link_up_)));
        link_test_button_->setText(muted ? QStringLiteral("Восстановить связь") :
                                           QStringLiteral("Потеря связи"));
        bar_->adjustSize();
    }
}

void MainWindow::onInspectionClicked() {
    const bool idle = mode_ == mapproto::MODE_MANUAL;
    input_.releaseKeys();
    if (idle) {
        QInputDialog dialog(this);
        dialog.setWindowTitle(QStringLiteral("Осмотр зоны"));
        dialog.setLabelText(QStringLiteral("Дистанция вперёд, см"));
        dialog.setInputMode(QInputDialog::IntInput);
        dialog.setIntRange(mapproto::MIN_INSPECTION_CM, mapproto::MAX_INSPECTION_CM);
        dialog.setIntStep(10);
        dialog.setIntValue(inspection_cm_);
        dialog.setOkButtonText(QStringLiteral("Начать"));
        dialog.setCancelButtonText(QStringLiteral("Отмена"));
        const bool ok = dialog.exec() == QDialog::Accepted;
        video_widget_->setFocus();
        if (!ok || !command_up_ || !map_link_up_ || mode_ != mapproto::MODE_MANUAL) return;
        inspection_cm_ = dialog.intValue();
        map_client_.requestInspection(static_cast<uint16_t>(inspection_cm_));
    } else {
        map_client_.requestStop();
    }
    if (map_view_) map_view_->clearPendingGoal();
    // Showing the map when autonomy starts saves the operator a click at exactly
    // the moment they want to watch where the robot goes.
    if (idle && map_button_ && !map_button_->isChecked()) {
        map_button_->setChecked(true);
        onMapToggled();
    }
}

void MainWindow::onLinkTestClicked() {
    input_.releaseKeys();
    const bool mute = !conn_.commandMuted();
    if (mute && (!command_up_ || !map_link_up_)) return;
    conn_.muteCommands(mute);
    if (mute && !map_button_->isChecked()) {
        map_button_->setChecked(true);
        onMapToggled();
    }
    video_widget_->setFocus();
    updateMissionButtons();
}

void MainWindow::onResetSlamClicked() {
    // Ask first. The map is minutes of driving, the button sits next to Explore,
    // and there is no undo -- the grid is gone the moment the robot acts on it.
    QMessageBox dialog(QMessageBox::Question, QStringLiteral("Сброс карты"),
        QStringLiteral("Удалить текущую карту и начать построение с места, где стоит робот?"
                       "\n\nРобот остановит автономную миссию и перейдёт в ручной режим."),
        QMessageBox::Yes | QMessageBox::No, this);
    dialog.button(QMessageBox::Yes)->setText(QStringLiteral("Сбросить"));
    dialog.button(QMessageBox::No)->setText(QStringLiteral("Отмена"));
    dialog.setDefaultButton(QMessageBox::No);
    const int answer = dialog.exec();
    video_widget_->setFocus();  // the dialog took it
    if (answer != QMessageBox::Yes) return;

    map_client_.requestResetSlam();
    // Drop what is on screen now rather than leaving the old map up until the
    // robot has rebuilt one: it is about to stop meaning anything.
    if (map_view_) {
        map_view_->clearMap();
        map_view_->clearPendingGoal();
    }
    mode_ = mapproto::MODE_MANUAL;
    updateMissionButtons();
}

void MainWindow::onGoalPicked(float x, float y) {
    map_client_.requestGoal(x, y);
    video_widget_->setFocus();  // keep the keys driving
}

void MainWindow::onGoalCleared() {
    // Cancelling a destination means handing the robot back, which is the same
    // thing as asking it to stop exploring.
    map_client_.requestStop();
    video_widget_->setFocus();
}

void MainWindow::onMapToggled() {
    if (!map_view_ || !map_button_) return;
    map_view_->setCompact(!map_button_->isChecked());
    layoutOverlays();
    video_widget_->setFocus();  // keep the keys driving the robot
}

void MainWindow::onMapFrame(MapFrame frame) {
    mode_ = frame.mode;
    if (map_view_) map_view_->setMap(frame);
    updateMissionButtons();
}

void MainWindow::onMapStatus(bool connected) {
    map_link_up_ = connected;
    if (!connected) {
        mode_ = mapproto::MODE_MANUAL;
        if (map_view_) {
            map_view_->clearMap();
            map_view_->clearPendingGoal();
        }
    }
    if (map_view_) map_view_->setLinkStatus(connected);
    updateMissionButtons();
}

void MainWindow::onConnectClicked() {
    if (conn_.running()) {
        input_.releaseKeys();
        const bool stopped = conn_.stop();
        video_.stop();
        map_client_.stop();
        code_timeout_->stop();
        code_socket_->abort();
        hud_->setCodeStatus(HudOverlay::CodeStatus::Offline);
        onMapStatus(false);
        map_view_->clearMap();
        setMouseCaptured(false);
        connected_at_ = -1;
        last_telemetry_ = -1;
        arrivals_.clear();
        hud_->clearTelemetry();
        hud_->setLinkQuality(-1);
        yaw_view_->clearActualYaw();
        connect_button_->setText(QStringLiteral("Подключиться"));
        if (!stopped)
            QMessageBox::warning(this, QStringLiteral("Нет подтверждения"),
                QStringLiteral("Робот не подтвердил остановку. При обрыве связи он может выполнять возврат."));
        return;
    }

    connected_host_ = host_edit_->text().trimmed();
    conn_.start(connected_host_, static_cast<uint16_t>(command_port_->value()),
                static_cast<uint16_t>(telemetry_port_->value()));
    video_.start(static_cast<quint16>(video_port_->value()), video_widget_->winId());
    map_client_.start(connected_host_, static_cast<uint16_t>(map_port_->value()));
    hud_->setCodeStatus(HudOverlay::CodeStatus::Checking);
    requestCodeStatus();
    updateVideoRect();
    connected_at_ = uptime_.elapsed();
    arrivals_.clear();
    connect_button_->setText(QStringLiteral("Отключиться"));
    video_widget_->setFocus();
    layoutOverlays();
    // The sink creates its window a moment later, on top of ours: claim the
    // z-order back once it exists.
    QTimer::singleShot(700, this, [this] { layoutOverlays(); });
}

void MainWindow::onTelemetry(proto::Telemetry telemetry) {
    if (!telemetry_file_.isOpen()) {
        const QString folder = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/sessions";
        QDir().mkpath(folder);
        telemetry_file_.setFileName(folder + "/telemetry-" + QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmmss-zzz") + ".csv");
        if (telemetry_file_.open(QIODevice::WriteOnly | QIODevice::Text))
            telemetry_file_.write("utc,cpu_temp,battery,front,front_right,back_right,back,back_left,front_left,pitch,yaw\n");
    }
    if (telemetry_file_.isOpen()) {
        QTextStream row(&telemetry_file_);
        row << QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs) << ',' << telemetry.cpu_temp << ',' << telemetry.battery_level;
        for (auto sector : telemetry.sectors) row << ',' << static_cast<int>(sector);
        row << ',' << telemetry.camera.pitch << ',' << telemetry.camera.yaw << '\n';
        row.flush();
        telemetry_file_.flush();
    }
    last_telemetry_ = uptime_.elapsed();
    arrivals_.push_back(last_telemetry_);
    if (arrivals_.size() > 2 * static_cast<size_t>(kQualityWindowMs / proto::TELEMETRY_PERIOD_MS))
        arrivals_.pop_front();
    hud_->setTelemetry(telemetry.cpu_temp, telemetry.battery_level);
    yaw_view_->setActualYaw(telemetry.camera.yaw);
    yaw_view_->setSectors(telemetry.sectors);
    updateQuality();
}

void MainWindow::onCommandStatus(bool connected) {
    if (!connected) input_.releaseKeys();
    command_up_ = connected;
    hud_->setLinkStatus(command_up_, telemetry_up_);
    updateMissionButtons();
    updateQuality();
}

void MainWindow::onTelemetryStatus(bool connected) {
    telemetry_up_ = connected;
    hud_->setLinkStatus(command_up_, telemetry_up_);
    if (!connected) {
        telemetry_file_.close();
        last_telemetry_ = -1;
        arrivals_.clear();
        hud_->clearTelemetry();
        yaw_view_->clearActualYaw();
        yaw_view_->clearSectors();
    }
    updateQuality();
}

// Quality = share of the telemetry that actually arrived in the last window.
// The protocol carries no sequence numbers or timestamps, so the fixed 100 ms
// send rate is the only reference available.
void MainWindow::updateQuality() {
    if (!conn_.running() || connected_at_ < 0 || !command_up_ || !telemetry_up_) {
        hud_->setLinkQuality(conn_.running() ? 0 : -1);
        return;
    }

    const qint64 now = uptime_.elapsed();
    while (!arrivals_.empty() && arrivals_.front() < now - kQualityWindowMs) arrivals_.pop_front();

    // Right after connecting the window is still filling up, so measure only the
    // time actually spent connected.
    const qint64 window = std::min<qint64>(kQualityWindowMs, now - connected_at_);
    if (window < proto::TELEMETRY_PERIOD_MS) return;  // too early to judge

    const int expected = static_cast<int>(window / proto::TELEMETRY_PERIOD_MS);
    const int received = static_cast<int>(arrivals_.size());
    hud_->setLinkQuality(std::clamp(received * 100 / std::max(1, expected), 0, 100));
}

void MainWindow::tick() {
    if (conn_.running() && uptime_.elapsed() >= next_code_check_) requestCodeStatus();
    const bool fresh = last_telemetry_ >= 0 && uptime_.elapsed() - last_telemetry_ < kTelemetryStaleMs;
    if (!fresh) {
        hud_->clearTelemetry();
        yaw_view_->clearActualYaw();
    }
    yaw_view_->setDesiredYaw(slot_.get().camera.yaw);
    updateQuality();
}

void MainWindow::requestCodeStatus() {
    next_code_check_ = uptime_.elapsed() + kCodeStatusPeriodMs;
    code_timeout_->start(kCodeStatusTimeoutMs);
    code_socket_->connectToHost(connected_host_, kCodeStatusPort);
}

void MainWindow::finishCodeStatus() {
    code_timeout_->stop();
    const QByteArray text = code_socket_->canReadLine() ? code_socket_->readLine().trimmed()
                                                      : QByteArray{};
    code_socket_->abort();

    using Status = HudOverlay::CodeStatus;
    auto status = Status::Unknown;
    if (text == "current") status = Status::Current;
    else if (text == "build-failed") status = Status::BuildFailed;
    else if (text == "fetch-failed") status = Status::FetchFailed;
    else if (text == "checking") status = Status::Checking;
    else if (text == "disabled") status = Status::Disabled;
    hud_->setCodeStatus(status);
}

void MainWindow::handleKey(QKeyEvent* event, bool pressed) {
    // On a modifier release Qt may still report it in modifiers(), so the Shift
    // key itself is judged by the event type.
    const bool shift = event->key() == Qt::Key_Shift
                           ? pressed
                           : event->modifiers().testFlag(Qt::ShiftModifier);
    input_.setShift(shift);

    if (event->isAutoRepeat() && !pressed) return;
    const int vk = virtualKey(event);
    const bool handled = pressed ? input_.keyPress(vk, event->isAutoRepeat())
                                 : input_.keyRelease(vk);
    // Touching a driving key cancels autonomy -- the ROBOT does that, the moment
    // a non-zero command reaches it, and the next map frame reports the new mode.
    // All there is to do here is stop drawing a destination nobody is driving to.
    if (handled && pressed && map_view_) map_view_->clearPendingGoal();
    if (handled) return;
    if (pressed)
        QMainWindow::keyPressEvent(event);
    else
        QMainWindow::keyReleaseEvent(event);
}

void MainWindow::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape) {
        setMouseCaptured(false);
        return;
    }
    if (event->key() == Qt::Key_F11) {
        if (isFullScreen())
            showNormal();
        else
            showFullScreen();
        return;
    }
    handleKey(event, true);
}

void MainWindow::keyReleaseEvent(QKeyEvent* event) { handleKey(event, false); }

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (watched != video_widget_) return QMainWindow::eventFilter(watched, event);

    switch (event->type()) {
        // The central widget only gets its real geometry from the layout pass
        // that runs after showEvent. Everything except the connect bar is
        // placed from area.right()/bottom(), so laying out against the
        // pre-layout size pushes those overlays off the window entirely.
        case QEvent::Resize:
            layoutOverlays();
            break;
        case QEvent::MouseMove:
            handleMouseMove(static_cast<QMouseEvent*>(event)->pos());
            return true;
        case QEvent::MouseButtonPress:
            if (static_cast<QMouseEvent*>(event)->button() == Qt::LeftButton) {
                setMouseCaptured(true);
                return true;
            }
            break;
        case QEvent::KeyPress:
            keyPressEvent(static_cast<QKeyEvent*>(event));
            return true;
        case QEvent::KeyRelease:
            keyReleaseEvent(static_cast<QKeyEvent*>(event));
            return true;
        case QEvent::FocusOut:
            setMouseCaptured(false);
            // Key releases go to whoever took the focus, so held keys would
            // stay held here and keep the robot driving.
            input_.releaseKeys();
            break;
        default:
            break;
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::handleMouseMove(const QPoint& pos) {
    // The camera only moves while the pointer is captured; with the cursor
    // visible, mouse movement is ignored.
    if (!mouse_captured_) return;

    // Warp back to the centre after every move, so the camera keeps turning
    // instead of stopping when the pointer hits the window edge.
    const QPoint center(video_widget_->width() / 2, video_widget_->height() / 2);
    const QPoint delta = pos - center;
    if (delta.isNull()) return;
    input_.mouseDelta(delta.x(), delta.y());
    yaw_view_->setDesiredYaw(slot_.get().camera.yaw);
    QCursor::setPos(video_widget_->mapToGlobal(center));
}

void MainWindow::setMouseCaptured(bool captured) {
    if (captured == mouse_captured_) return;
    mouse_captured_ = captured;

    if (captured) {
        video_widget_->setCursor(Qt::BlankCursor);
        video_widget_->setFocus();
        QCursor::setPos(video_widget_->mapToGlobal(
            QPoint(video_widget_->width() / 2, video_widget_->height() / 2)));
    } else {
        video_widget_->unsetCursor();
    }
}
