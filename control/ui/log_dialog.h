#pragma once
#include <QDialog>
#include <QString>
#include <atomic>
#include <thread>

class QLabel;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;

// Shows the tail of the robot's black-box log, fetched over the log channel
// (common/log_protocol.h, port 5005). Each Refresh is one short connection, made
// on a worker thread so the window -- and driving -- never wait on the network.
class LogDialog : public QDialog {
    Q_OBJECT

public:
    LogDialog(const QString& host, QWidget* parent = nullptr);
    ~LogDialog() override;

private:
    void refresh();
    void showResult(bool ok, const QString& text);

    QString host_;
    QPlainTextEdit* text_ = nullptr;
    QSpinBox* lines_ = nullptr;
    QPushButton* refresh_button_ = nullptr;
    QLabel* status_ = nullptr;
    std::thread worker_;
    std::atomic<bool> busy_{false};
};
