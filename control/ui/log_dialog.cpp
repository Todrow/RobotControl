#include "log_dialog.h"

#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollBar>
#include <QSpinBox>
#include <QVBoxLayout>
#include <chrono>
#include <string>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QStandardPaths>

#include "../../common/log_protocol.h"
#include "../net/tcp_connection.h"

namespace {

// recvAll gives up after a short socket timeout when nothing arrives; the robot
// may take a moment to read the segments, so keep asking until this deadline.
bool recvWithDeadline(TcpConnection& conn, void* data, size_t size,
                      std::chrono::steady_clock::time_point deadline) {
    for (;;) {
        const auto result = conn.recvAll(data, size);
        if (result == TcpConnection::Result::Ok) return true;
        if (result == TcpConnection::Result::Error) return false;
        if (std::chrono::steady_clock::now() >= deadline) return false;
    }
}

// One request, one reply. Returns false with a reason in `text` on failure.
bool fetchLog(const std::string& host, uint32_t max_lines, QString& text) {
    TcpConnection conn;
    if (!conn.connectTo(host, logproto::LOG_PORT, 2000)) {
        text = QStringLiteral("Не удалось подключиться к %1:%2").arg(QString::fromStdString(host)).arg(logproto::LOG_PORT);
        return false;
    }
    const logproto::LogRequest request{max_lines};
    if (conn.sendAll(&request, sizeof(request)) != TcpConnection::Result::Ok) {
        text = QStringLiteral("Не удалось отправить запрос");
        return false;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    uint32_t size = 0;
    if (!recvWithDeadline(conn, &size, sizeof(size), deadline) || size > logproto::MAX_REPLY_BYTES) {
        text = QStringLiteral("Робот не ответил");
        return false;
    }
    std::string body(size, '\0');
    if (size > 0 && !recvWithDeadline(conn, body.data(), size, deadline)) {
        text = QStringLiteral("Ответ получен не полностью");
        return false;
    }
    text = QString::fromUtf8(body.data(), static_cast<int>(body.size()));
    return true;
}

}  // namespace

LogDialog::LogDialog(const QString& host, QWidget* parent) : QDialog(parent), host_(host) {
    setWindowTitle(QStringLiteral("Журнал робота — %1").arg(host));
    resize(900, 550);

    text_ = new QPlainTextEdit(this);
    text_->setReadOnly(true);
    text_->setLineWrapMode(QPlainTextEdit::NoWrap);
    text_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));

    lines_ = new QSpinBox(this);
    lines_->setRange(1, static_cast<int>(logproto::MAX_LINES));
    lines_->setValue(500);
    refresh_button_ = new QPushButton(QStringLiteral("Обновить"), this);
    status_ = new QLabel(this);
    connect(refresh_button_, &QPushButton::clicked, this, &LogDialog::refresh);

    auto* controls = new QHBoxLayout;
    controls->addWidget(new QLabel(QStringLiteral("Строк"), this));
    controls->addWidget(lines_);
    controls->addWidget(refresh_button_);
    controls->addWidget(status_, 1);
    auto* layout = new QVBoxLayout(this);
    layout->addLayout(controls);
    layout->addWidget(text_);

    refresh();
}

LogDialog::~LogDialog() {
    if (worker_.joinable()) worker_.join();
}

void LogDialog::refresh() {
    if (busy_.exchange(true)) return;
    if (worker_.joinable()) worker_.join();
    refresh_button_->setEnabled(false);
    status_->setText(QStringLiteral("Загрузка…"));
    const std::string host = host_.toStdString();
    const auto max_lines = static_cast<uint32_t>(lines_->value());
    worker_ = std::thread([this, host, max_lines] {
        QString text;
        const bool ok = fetchLog(host, max_lines, text);
        // Queued: runs on the UI thread. The destructor joins this thread
        // first, so the dialog is still alive when the call is posted.
        QMetaObject::invokeMethod(this, [this, ok, text] { showResult(ok, text); }, Qt::QueuedConnection);
    });
}

void LogDialog::showResult(bool ok, const QString& text) {
    busy_.store(false);
    refresh_button_->setEnabled(true);
    if (!ok) {
        status_->setText(text);
        return;
    }
    text_->setPlainText(text);
    const QString folder = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/sessions";
    QDir().mkpath(folder);
    QFile saved(folder + "/robot-log-" + QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmmss-zzz") + ".log");
    if (saved.open(QIODevice::WriteOnly)) saved.write(text.toUtf8());
    text_->verticalScrollBar()->setValue(text_->verticalScrollBar()->maximum());
    status_->setText(QStringLiteral("Получено строк: %1").arg(text.count(QLatin1Char('\n'))));
}
