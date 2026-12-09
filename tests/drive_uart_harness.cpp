#include "control_loop.h"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace {
volatile std::sig_atomic_t stopping = 0;
void requestStop(int) { stopping = 1; }
}

// Run the real control loop without camera, telemetry or GStreamer. The parent
// test owns the PTY and sends ordinary DesiredState frames over TCP, so this
// exercises the whole path the robot uses: link -> supervisor -> control ->
// drive, including the safety gate and the link-loss manoeuvre.
int main(int argc, char** argv) {
    if (argc != 3 && argc != 4) return 2;
    std::signal(SIGTERM, requestStop);
    std::signal(SIGINT, requestStop);
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    RobotOptions options;
    options.command_port = static_cast<uint16_t>(std::strtoul(argv[1], nullptr, 10));
    options.drive_uart.enabled = true;
    options.drive_uart.device = argv[2];
    RobotState state;
    state.measurement_requested.store(1);
    VideoTarget target("");
    std::thread loop([&] { runControlLoop(options, state, target); });
    auto moving_since = std::chrono::steady_clock::time_point{};
    const std::string scenario = argc == 4 ? argv[3] : "clear";
    bool light_reported = false;
    bool imu_reported = false, imu_stale_reported = false;
    float last_imu = 0;
    while (state.running.load() && !stopping) {
        const auto now = std::chrono::steady_clock::now();
        if (scenario == "imu") {
            const auto heading = state.imu.yawHeadingDeg(std::chrono::milliseconds(500));
            if (heading && (!imu_reported || *heading != last_imu)) {
                std::printf("IMU_RECORDED deg=%.2f\n", *heading);
                last_imu = *heading;
                imu_reported = true;
            } else if (!heading && imu_reported && !imu_stale_reported) {
                std::printf("IMU_STALE\n");
                imu_stale_reported = true;
            }
        }
        if (!light_reported && state.measurement_completed.load() == 1) {
            std::printf("LIGHT_RECORDED raw=%.0f mv=%d\n", state.light_value.load(), state.light_millivolts.load());
            light_reported = true;
        }
        if (state.drive_direction.load() != proto::Direction::STOP &&
            moving_since == std::chrono::steady_clock::time_point{}) moving_since = now;
        const bool moved = moving_since != std::chrono::steady_clock::time_point{};
        if (scenario != "none" && !(scenario == "stale" && moved)) {
            const bool obstacle = scenario == "obstacle" && moved &&
                now-moving_since > std::chrono::milliseconds(100);
            state.obstacles.update({obstacle ? 50.0f : 2000.0f, 2000, 2000, 2000, 2000, 2000},
                options.lidar.zone, 0, proto::Direction::STOP);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    state.running.store(false);
    loop.join();
    return state.failed.load() ? 1 : 0;
}
