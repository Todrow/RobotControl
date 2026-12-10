#include "systems/rpi/link/socket_utils.h"
#include "tuning.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "systems/rpi/lidar/lidar_reader.h"
#include "systems/rpi/lidar/lidar_distances.h"
#include "systems/rpi/lidar/scan.h"
#include "systems/rpi/lidar/scan_processing.h"
#include "systems/rpi/lidar/rotation_compensation.h"
#include "systems/rpi/drive/drive_controller.h"

#ifdef _WIN32
#include <windows.h>
// <windows.h> (pulled in by socket_utils.h too) defines ERROR as a macro, and
// the SDK has an enumerator by that name.
#undef ERROR

#include "ldlidar_driver/ldlidar_driver_win.h"
#else
#include <dirent.h>
#include <cstring>

#include "ldlidar_driver/ldlidar_driver_linux.h"
#endif

namespace {

#ifdef _WIN32
using LidarDriver = ldlidar::LDLidarDriverWinInterface;
#else
using LidarDriver = ldlidar::LDLidarDriverLinuxInterface;
#endif

// LDROBOT STL-19P; the SDK drives it as LD_19 at 230400 bit/s.
constexpr ldlidar::LDType kLidarType = ldlidar::LDType::LD_19;
constexpr uint32_t kBaudrate = 230400;

constexpr float kScanMaxRangeMm = tuning::lidar::scan_max_range_mm;

// How long to wait for the port to name itself / for the first scan.
constexpr int64_t kCommTimeoutMs = tuning::lidar::comm_timeout_ms;
// Consecutive failed reads before the device is closed and reopened. At the
// default period that is a couple of seconds of silence.
constexpr int kMaxReadFailures = tuning::lidar::max_read_failures;

// ---------------------------------------------------------------------------
//  Port discovery. Nothing is configured: every serial device the system
//  offers is tried in turn, and the one that answers with a parsable scan is
//  the lidar. A port that belongs to something else fails WaitLidarComm and is
//  released again.
// ---------------------------------------------------------------------------
std::vector<std::string> candidatePorts() {
    std::vector<std::string> ports;
#ifdef _WIN32
    // HARDWARE\DEVICEMAP\SERIALCOMM lists exactly the COM ports that exist now.
    HKEY key = nullptr;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &key) !=
        ERROR_SUCCESS)
        return ports;
    for (DWORD index = 0;; ++index) {
        char name[256];
        char value[256];
        DWORD name_len = sizeof name;
        DWORD value_len = sizeof value;
        DWORD type = 0;
        const LONG status = RegEnumValueA(key, index, name, &name_len, nullptr, &type,
                                          reinterpret_cast<LPBYTE>(value), &value_len);
        if (status != ERROR_SUCCESS) break;
        if (type == REG_SZ && value_len > 0) ports.emplace_back(value);
    }
    RegCloseKey(key);
#else
    // USB-serial adapters (the lidar's CP210x among them) show up as ttyUSB*,
    // CDC-ACM ones as ttyACM*. The Pi's own GPIO UART is deliberately not
    // touched: that one belongs to the drive.
    if (DIR* dev = opendir("/dev")) {
        while (const dirent* entry = readdir(dev)) {
            if (std::strncmp(entry->d_name, "ttyUSB", 6) == 0 ||
                std::strncmp(entry->d_name, "ttyACM", 6) == 0)
                ports.emplace_back(std::string("/dev/") + entry->d_name);
        }
        closedir(dev);
    }
    std::sort(ports.begin(), ports.end());
#endif
    return ports;
}

bool connectPort(LidarDriver* driver, const std::string& port) {
#ifdef _WIN32
    PortParams params;  // PortParams/BaudRate live in the global namespace.
    params.baudrate = BaudRate::Baud230400;
    std::string name = port;
    return driver->Connect(kLidarType, name, params);
#else
    return driver->Connect(kLidarType, port, kBaudrate);
#endif
}

void closeLidar(LidarDriver* driver) {
    if (driver == nullptr) return;
    driver->Stop();
    driver->Disconnect();
    LidarDriver::Destory(driver);
}

// Opens the first port that actually answers as a lidar. Returns nullptr if no
// port did; the caller retries, so a lidar plugged in later is still found.
LidarDriver* openLidar(std::string& opened_port, const LidarOptions& options) {
    const auto ports = options.device.empty() ? candidatePorts() :
        std::vector<std::string>{options.device};
    for (const std::string& port : ports) {
        LidarDriver* driver = LidarDriver::Create();
        driver->RegisterGetTimestampFunctional([]() -> uint64_t {
            return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                             std::chrono::steady_clock::now().time_since_epoch())
                                             .count());
        });
        driver->EnablePointCloudDataFilter(true);  // drops the trailing false points

        if (connectPort(driver, port)) {
            if (driver->WaitLidarComm(kCommTimeoutMs) && driver->Start()) {
                opened_port = port;
                return driver;
            }
            driver->Disconnect();
        }
        LidarDriver::Destory(driver);
    }
    return nullptr;
}

// Deterministic virtual room for exercising the actual command -> scan -> map path.
struct SimSegment {
    float ax, ay, bx, by;
};

const SimSegment kSimRoom[] = {
    {-2.5f, -2.0f, 2.5f, -2.0f},  {2.5f, -2.0f, 2.5f, 2.0f},
    {2.5f, 2.0f, 0.6f, 2.0f},     // wall stops short: doorway from 0.6 to -0.6
    {-0.6f, 2.0f, -2.5f, 2.0f},   {-2.5f, 2.0f, -2.5f, -2.0f},
    // A corridor beyond the door supplies real far returns. An infinite void
    // would correctly be Unknown and stop a 360-degree turn as a blind sector.
    {0.6f, 2.0f, 0.6f, 4.0f}, {-0.6f, 2.0f, -0.6f, 4.0f},
    {-0.6f, 4.0f, 0.6f, 4.0f},
    {1.0f, 0.2f, 1.4f, 0.2f},     {1.4f, 0.2f, 1.4f, 0.6f},
    {1.4f, 0.6f, 1.0f, 0.6f},     {1.0f, 0.6f, 1.0f, 0.2f},
};

float simCastRay(float ox, float oy, float angle) {
    const float dx = std::cos(angle);
    const float dy = std::sin(angle);
    float nearest = -1.0f;
    for (const SimSegment& wall : kSimRoom) {
        const float ex = wall.bx - wall.ax;
        const float ey = wall.by - wall.ay;
        const float denominator = dx * ey - dy * ex;
        if (std::fabs(denominator) < 1e-9f) continue;
        const float t = ((wall.ax - ox) * ey - (wall.ay - oy) * ex) / denominator;
        const float u = ((wall.ax - ox) * dy - (wall.ay - oy) * dx) / denominator;
        if (t <= 0.0f || u < 0.0f || u > 1.0f) continue;
        if (nearest < 0.0f || t < nearest) nearest = t;
    }
    return nearest;
}

LaserScan simulatedScan(const Pose2D& pose) {
    LaserScan scan;
    scan.points.reserve(360);
    for (int degree = 0; degree < 360; ++degree) {
        const float bearing = static_cast<float>(degree) * 3.14159265358979f / 180.0f;
        const float range = simCastRay(pose.x, pose.y, pose.theta + bearing);
        if (range <= 0.0f || range > kScanMaxRangeMm / 1000.0f) continue;
        scan.points.push_back({range * std::cos(bearing), range * std::sin(bearing)});
    }
    scan.stamp = std::chrono::steady_clock::now();
    return scan;
}

void runSimulated(const RobotOptions& options, RobotState& state) {
    Pose2D pose;
    auto previous = net::Clock::now();
    auto next = previous;
    while (state.running.load()) {
        const auto now = net::Clock::now();
        const float dt = std::min(0.2f, std::chrono::duration<float>(now - previous).count());
        previous = now;
        const auto direction = state.drive_direction.load();
        const float speed = state.drive_speed.load();
        const auto wheels = driveWheelPower({direction, speed});
        const float vr = wheels.right * options.lidar.zone.max_speed_mm_s / 100000.0f;
        const float vl = wheels.left * options.lidar.zone.max_speed_mm_s / 100000.0f;
        const float turn = (vr - vl) / tuning::lidar::simulated_track_m * dt;
        const float distance = (vr + vl) * 0.5f * dt;
        pose.x += distance * std::cos(pose.theta + turn * 0.5f);
        pose.y += distance * std::sin(pose.theta + turn * 0.5f);
        pose.theta = std::remainder(pose.theta + turn, 2.0f * lidar_processing::kPi);
        auto scan = simulatedScan(pose);
        ldlidar::Points2D polar;
        polar.reserve(scan.size());
        for (const auto& point : scan.points) {
            const float angle = lidar_processing::robotAngle(
                -std::atan2(point.y, point.x) * 180.0f / lidar_processing::kPi, 0.0f, false);
            polar.emplace_back(angle, static_cast<uint16_t>(std::hypot(point.x, point.y) * 1000.0f), 100);
        }
        const auto converted = lidar_processing::convert(polar,
            static_cast<float>(options.lidar.sector_range_mm), 0.0f, false, options.lidar.footprint);
        state.obstacles.update(converted.distances, options.lidar.zone,
            speed * options.lidar.zone.max_speed_mm_s, direction, scan.stamp, &converted.turn_distances,
            &scan, options.lidar.footprint);
        state.scans.publish(std::move(scan));
        if (options.simulate_light) {
            state.publishLightSample(2048, 1250);
        }

        next += std::chrono::milliseconds(options.lidar.period_ms);
        // A late cycle must not turn into a burst of catch-up samples.
        if (next < net::Clock::now()) next = net::Clock::now();
        net::sleepUntil(next, state.running);
    }
}

}  // namespace

void runLidarReader(const RobotOptions& options, RobotState& state) {
    if (options.lidar.source == LidarSource::Disabled) {
        // Publishing nothing is not the same as publishing "clear": every sector
        // stays Unknown, and control shows it as unknown rather than as free space.
        std::printf("[lidar] disabled; all sectors report Unknown\n");
        return;
    }

    if (options.lidar.source == LidarSource::Simulated) {
        std::printf("[lidar] SIMULATED distances; red %.0f..%.0f mm (speed-scaled), every %d ms\n",
                    static_cast<double>(options.lidar.zone.red_base_mm),
                    static_cast<double>(options.lidar.zone.red_max_mm),
                    options.lidar.period_ms);
        runSimulated(options, state);
        return;
    }

    std::printf("[lidar] STL-19P, range %d mm; red %.0f..%.0f mm (speed-scaled), every %d ms\n",
                options.lidar.sector_range_mm,
                static_cast<double>(options.lidar.zone.red_base_mm),
                static_cast<double>(options.lidar.zone.red_max_mm),
                options.lidar.period_ms);

    // A scan is a full revolution, so never wait less than one; the loop below
    // owns the pacing, this is only the ceiling on one blocking read.
    const int64_t read_timeout_ms = std::max(200, options.lidar.period_ms * 2);

    LidarDriver* driver = nullptr;
    std::string port;
    int read_failures = 0;
    ldlidar::Points2D scan;
    auto next = net::Clock::now();

    while (state.running.load()) {
        if (driver == nullptr) {
            driver = openLidar(port, options.lidar);
            if (driver == nullptr) {
                // No lidar on any port yet. Publishing nothing leaves every
                // sector Unknown, which is what an unmeasured sector is.
                std::fprintf(stderr, "[lidar] no lidar found on any serial port; retrying\n");
                net::sleepUntil(net::Clock::now() + std::chrono::seconds(2), state.running);
                continue;
            }
            std::printf("[lidar] running on %s\n", port.c_str());
            read_failures = 0;
            next = net::Clock::now();
        }

        if (driver->GetLaserScanData(scan, read_timeout_ms) == ldlidar::LidarStatus::NORMAL) {
            read_failures = 0;
            const float commanded_mm_s =
                state.drive_speed.load() * options.lidar.zone.max_speed_mm_s;
            auto converted = lidar_processing::convert(scan,
                static_cast<float>(options.lidar.sector_range_mm),
                options.lidar.front_offset_deg, options.lidar.mirror_angle, options.lidar.footprint);
            // SDK timestamps use the registered steady clock. Age from the
            // oldest beam, not publication time: queued scans must not look new.
            auto stamp = net::Clock::now();
            for (const auto& point : scan) {
                if (point.stamp == 0) continue;
                const auto beam = net::Clock::time_point(std::chrono::duration_cast<net::Clock::duration>(
                    std::chrono::nanoseconds(point.stamp)));
                stamp = std::min(stamp, beam);
            }
            if (net::Clock::now() - stamp > std::chrono::milliseconds(options.lidar.max_age_ms))
                continue;
            converted.scan.stamp = stamp;
            LaserScan safety_scan;
            const LaserScan* travel_scan = &converted.scan;
            const auto headings = state.imu.recent(net::Clock::now());
            if (!headings.empty()) {
                safety_scan = converted.scan;
                appendRotatedSafetyHits(safety_scan, headings);
                travel_scan = &safety_scan;
            }
            state.obstacles.update(
                converted.distances,
                options.lidar.zone, commanded_mm_s, state.drive_direction.load(), stamp,
                &converted.turn_distances, travel_scan, options.lidar.footprint);
            // Second, independent product: the full revolution for SLAM. The
            // verdicts above are unaffected by anything that happens to it.
            state.scans.publish(std::move(converted.scan));
        } else if (++read_failures >= kMaxReadFailures) {
            // Unplugged, unpowered or wedged. Drop the handle and look for it
            // again; the last sample ages out to Unknown on its own.
            std::fprintf(stderr, "[lidar] %s stopped sending data; reopening\n", port.c_str());
            closeLidar(driver);
            driver = nullptr;
            continue;
        }

        next += std::chrono::milliseconds(options.lidar.period_ms);
        // A late cycle must not turn into a burst of catch-up samples.
        if (next < net::Clock::now()) next = net::Clock::now();
        net::sleepUntil(next, state.running);
    }

    closeLidar(driver);
}
