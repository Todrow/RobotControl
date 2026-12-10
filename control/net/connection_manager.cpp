#include "connection_manager.h"

#include <algorithm>
#include <chrono>

#include "../state/desired_state_slot.h"

ConnectionManager::ConnectionManager(DesiredStateSlot& slot, QObject* parent)
    : QObject(parent), sender_(command_conn_, slot), telemetry_rx_(telemetry_conn_, this) {}

ConnectionManager::~ConnectionManager() { stop(); }

void ConnectionManager::start(const QString& host, uint16_t command_port, uint16_t telemetry_port) {
    stop();
    {
        std::lock_guard<std::mutex> lock(mtx_);
        host_ = host.toStdString();
        command_port_ = command_port;
        telemetry_port_ = telemetry_port;
    }
    running_.store(true);
    sender_.start();
    telemetry_rx_.start();
    thread_ = std::thread(&ConnectionManager::loop, this);
}

bool ConnectionManager::stop() {
    bool acknowledged = true;
    const bool was_running = running_.exchange(false);
    sender_.stop();
    if (was_running) {
        proto::DesiredState end{};
        end.drive_cmd.direction = proto::END_SESSION;
        const auto stopSession = [&] {
            uint8_t ack = 0;
            return command_conn_.sendAll(&end, sizeof(end)) == TcpConnection::Result::Ok &&
                   command_conn_.recvAll(&ack, sizeof(ack)) == TcpConnection::Result::Ok &&
                   ack == proto::END_SESSION_ACK;
        };
        acknowledged = stopSession();
        if (thread_.joinable()) thread_.join();
        if (!acknowledged && command_conn_.connectTo(host_, command_port_, kConnectTimeoutMs))
            acknowledged = stopSession();
    }
    telemetry_rx_.stop();
    command_conn_.close();
    telemetry_conn_.close();
    command_muted_.store(false);
    reopen_command_.store(false);
    sender_.setMuted(false);
    if (was_running) {
        emit commandStatusChanged(false);
        emit telemetryStatusChanged(false);
    }
    return acknowledged;
}

void ConnectionManager::muteCommands(bool mute) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (mute) {
        sender_.setMuted(true);
        command_muted_.store(true);
    } else {
        // The robot may have closed its side after the watchdog. Establish
        // a fresh connection before allowing queued command frames again.
        command_muted_.store(false);
        reopen_command_.store(true);
    }
}

void ConnectionManager::loop() {
    bool command_up = false;
    bool telemetry_up = false;
    auto next_try = std::chrono::steady_clock::now();

    while (running_.load()) {
        if (reopen_command_.exchange(false)) {
            command_conn_.close();
            {
                std::lock_guard<std::mutex> lock(mtx_);
                if (!command_muted_.load() && !reopen_command_.load()) sender_.setMuted(false);
            }
            next_try = std::chrono::steady_clock::now();
        }
        const auto attempt_start = std::chrono::steady_clock::now();
        if (attempt_start >= next_try) {
            std::string host;
            uint16_t cp, tp;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                host = host_;
                cp = command_port_;
                tp = telemetry_port_;
            }
            if (!command_muted_.load() && !command_conn_.connected())
                command_conn_.connectTo(host, cp, kConnectTimeoutMs);
            if (running_.load() && !telemetry_conn_.connected())
                telemetry_conn_.connectTo(host, tp, kConnectTimeoutMs);
            // Cadence counted from the start of the attempt, so a slow refusal
            // does not stretch the retry interval; never busy-retry either.
            next_try = std::max(attempt_start + std::chrono::milliseconds(kRetryMs),
                                std::chrono::steady_clock::now() + std::chrono::milliseconds(250));
        }

        const bool command_visible = command_conn_.connected() && !command_muted_.load();
        if (command_visible != command_up) {
            command_up = command_visible;
            emit commandStatusChanged(command_up);
        }
        if (telemetry_conn_.connected() != telemetry_up) {
            telemetry_up = !telemetry_up;
            emit telemetryStatusChanged(telemetry_up);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}
