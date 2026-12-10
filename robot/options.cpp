// socket_utils.h must come first on Windows: it pulls winsock2.h ahead of any
// header that could reach windows.h and break the ordering.
#include "systems/rpi/link/socket_utils.h"

#include "options.h"

#include "control/auto/planner.h"
#include "tuning.h"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <string>

void printUsage(const char* executable) {
    const RobotOptions defaults;
    std::printf(
        "Usage: %s [options]\n"
        "  --command-port PORT    TCP command listener (default %d)\n"
        "  --telemetry-port PORT  TCP system telemetry listener (default %d)\n"
        "  --video-port PORT      RTP/H264 UDP destination port (default %d)\n"
        "  --map-port PORT        TCP map + autonomy channel (default %d)\n"
        "  --video-host IPV4      Fixed Windows receiver; default: active command peer\n"
        "  --video-source SOURCE camera | test | none (default camera)\n"
        "  --camera INDEX        Camera index from rpicam-hello (0..255; default %d)\n"
        "  --width PIXELS        Even width, 16..1920 (default %d)\n"
        "  --height PIXELS       Even height, 16..1080 (default %d)\n"
        "  --fps FPS             Frame rate, 1..30 (default %d)\n"
        "  --bitrate BITS         H264 bitrate, 100000..25000000 (default %d)\n"
        "  --drive-uart          Enable Linux UART wheel commands to ESP32\n"
        "  --drive-uart-device P UART device (default %s)\n"
        "  --drive-uart-baud N   9600|19200|38400|57600|115200|230400 (default %d)\n"
        "  --imu-uart            Read IMU over drive UART (default with --drive-uart)\n"
        "  --no-imu-uart         Ignore UART heading data\n",
        executable,
        defaults.command_port,
        defaults.telemetry_port,
        defaults.video_port,
        defaults.map_port,
        defaults.camera_index,
        defaults.width,
        defaults.height,
        defaults.framerate,
        defaults.bitrate,
        defaults.drive_uart.device.c_str(),
        defaults.drive_uart.baud);
    std::printf(
        "  --lidar-source SOURCE real | sim | none (default real: the STL-19P lidar)\n"
        "  --inspection-distance-cm CM  Outbound inspection distance (10..300; default %.0f)\n"
        "  --simulate-light      Test measurement, only permitted with simulated lidar\n"
        "  --lidar-device PATH   Exact port, e.g. /dev/serial/by-id/... or COM5; default discover\n"
        "  --lidar-front-offset DEG  Sensor clockwise angle of robot front (-359..359)\n"
        "  --lidar-mirror        Reverse sensor angular direction\n"
        "  --stop-clearance MM   Minimum hull-to-wall gap, 100..1000 (default %d)\n"
        "  --obstacle-deceleration MMPS2  Measured minimum braking deceleration (default %.0f)\n"
        "  --lidar-period MS     Sector publish period, 10..1000 (default %d)\n"
        "  --lidar-max-age MS    Samples older than this read as Unknown (default %d)\n"
        "  --lidar-sector-range MM  Far clamp on sector distance; must exceed the red zone, 200..12000 (default %d)\n"
        "  --obstacle-red MM     Hull clearance at rest; grows with speed, 10..10000 (default %.0f)\n"
        "  --obstacle-red-max MM Ceiling the speed-scaled red zone never exceeds, 10..10000 (default %.0f)\n"
        "  --obstacle-yellow-margin MM  Yellow band width above the red zone, 10..10000 (default %.0f)\n"
        "  --obstacle-lookahead MS  Seconds of closing motion kept as margin, in ms, 0..5000 (default %.0f)\n"
        "  --obstacle-max-speed MMPS  Wheel speed at full throttle, for the commanded-speed floor, 50..5000 (default %.0f)\n"
        "  --obstacle-no-enforce Report Red sectors only; do not block drive commands\n"
        "  --no-slam             Do not build a map; disables exploring\n"
        "  --slam-min-score PCT  Match below this percent is rejected, 5..90 (default %.0f)\n"
        "  --explore-speed PCT   Autonomous drive speed, 5..100 (default %.0f)\n"
        "  --robot-front-mm MM   Lidar to front hull (default %.0f)\n"
        "  --robot-back-mm MM    Lidar to rear hull (default %.0f)\n"
        "  --robot-half-width-mm MM  Lidar to either side (default %.0f)\n"
        "  --robot-radius CM     Enclosing radius including corners, 5..100 (optional larger planning radius)\n"
        "  --obstacle-margin CM  Clear air kept beyond the hull when routing, 5..100 (default %.0f)\n",
        defaults.inspection_distance_m * 100.0,
        defaults.lidar.stop_clearance_mm,
        static_cast<double>(defaults.lidar.zone.deceleration_mm_s2),
        defaults.lidar.period_ms,
        defaults.lidar.max_age_ms,
        defaults.lidar.sector_range_mm,
        static_cast<double>(defaults.lidar.zone.red_base_mm),
        static_cast<double>(defaults.lidar.zone.red_max_mm),
        static_cast<double>(defaults.lidar.zone.yellow_margin_mm),
        defaults.lidar.zone.lookahead_s * 1000.0,
        static_cast<double>(defaults.lidar.zone.max_speed_mm_s),
        defaults.slam.min_score * 100.0,
        defaults.autonomy.speed * 100.0,
        defaults.lidar.footprint.front_m * 1000.0,
        defaults.lidar.footprint.back_m * 1000.0,
        defaults.lidar.footprint.half_width_m * 1000.0,
        defaults.autonomy.obstacle_margin_m * 100.0);
    std::printf(
        "  --servos              Enable Linux hardware PWM camera servos\n"
        "  --servo-pwm-chip PATH  /sys/class/pwm/pwmchipN; default: auto-detect Pi 4 PWM0\n"
        "  --pitch-channel N     PWM channel 0 or 1 (default %d)\n"
        "  --yaw-channel N       PWM channel 0 or 1 (default %d)\n"
        "  --pitch-min-us US      Pitch negative endpoint (default %d)\n"
        "  --pitch-center-us US   Pitch neutral pulse (default %d)\n"
        "  --pitch-max-us US      Pitch positive endpoint (default %d)\n"
        "  --yaw-min-us US        Yaw negative endpoint (default %d)\n"
        "  --yaw-center-us US     Yaw neutral pulse (default %d)\n"
        "  --yaw-max-us US        Yaw positive endpoint (default %d)\n"
        "  --pitch-invert         Reverse pitch movement\n"
        "  --yaw-invert           Reverse yaw movement\n"
        "  --log-dir PATH        Black-box log directory; default /mnt/blackbox when it is\n"
        "                        mounted, otherwise ~/Documents/RobotControl\n"
        "  --log-max-mb MB       Delete the oldest log segments beyond this, 0 = never (default %d)\n"
        "  --help                 Show this help\n"
        "Wheel UART requires --drive-uart: R:<percent>%%|L:<percent>%% followed by LF.\n"
        "Signed power: -100..100; LEFT/RIGHT pivot in place. UART: 8N1, no flow control.\n"
        "Camera servos require --servos and pwm-2chan setup.\n"
        "Lidar sectors: forward, forward-right, back-right, back, back-left, forward-left.\n"
        "Lidar: Unknown/stale sectors block motion; pivots check all six sectors.\n"
        "The stopping envelope includes hull radius, clearance, reaction and braking.\n"
        "Servo pulse limits: 500 <= min < center < max <= 2500 microseconds; 50 Hz.\n"
        "Telemetry: Linux CPU/battery sensors, applied PWM camera setpoint; NaN if unavailable.\n"
        "Camera: rpicam-vid on Raspberry Pi; ksvideosrc on Windows.\n",
        defaults.servos.pitch.channel,
        defaults.servos.yaw.channel,
        defaults.servos.pitch.min_us,
        defaults.servos.pitch.center_us,
        defaults.servos.pitch.max_us,
        defaults.servos.yaw.min_us,
        defaults.servos.yaw.center_us,
        defaults.servos.yaw.max_us,
        defaults.log_max_mb);
}

// Local to the parser: every numeric option shares one range check.
static bool integerOption(const std::string& name, const std::string& value, int minimum, int maximum,
                   int& result) {
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
        result < minimum || result > maximum) {
        std::fprintf(stderr, "%s must be an integer in %d..%d\n", name.c_str(), minimum, maximum);
        return false;
    }
    return true;
}

bool parseOptions(int argc, char* argv[], RobotOptions& options) {
    bool radius_set = false;
    bool imu_disabled = false;
    for (int i = 1; i < argc; ++i) {
        const std::string name = argv[i];
        if (name == "--simulate-light") { options.simulate_light = true; continue; }
        if (name == "--no-imu-uart") { imu_disabled = true; continue; }
        if (name == "--imu-uart") { options.drive_uart.imu_telemetry = true; continue; }
        if (name == "--lidar-mirror") { options.lidar.mirror_angle = true; continue; }
        if (name == "--drive-uart") {
            options.drive_uart.enabled = true;
            continue;
        }
        if (name == "--servos") {
            options.servos.enabled = true;
            continue;
        }
        if (name == "--obstacle-no-enforce") {
            options.lidar.enforce = false;
            continue;
        }
        if (name == "--no-slam") {
            options.slam.enabled = false;
            continue;
        }
        if (name == "--pitch-invert" || name == "--yaw-invert") {
            (name == "--pitch-invert" ? options.servos.pitch : options.servos.yaw).inverted = true;
            continue;
        }
        if (i + 1 >= argc) {
            std::fprintf(stderr, "Missing value for %s (use --help)\n", name.c_str());
            return false;
        }
        const std::string value = argv[++i];
        int number = 0;
        if (name == "--command-port" || name == "--telemetry-port" || name == "--video-port" ||
            name == "--map-port") {
            if (!integerOption(name, value, 1, 65535, number)) return false;
            const auto port = static_cast<uint16_t>(number);
            if (name == "--command-port") options.command_port = port;
            else if (name == "--telemetry-port") options.telemetry_port = port;
            else if (name == "--map-port") options.map_port = port;
            else options.video_port = port;
        } else if (name == "--video-host") {
            if (!net::isIPv4(value)) {
                std::fprintf(stderr, "--video-host must be a numeric IPv4 address\n");
                return false;
            }
            options.video_host = value;
        } else if (name == "--video-source") {
            if (value == "camera") options.video_source = VideoSource::Camera;
            else if (value == "test") options.video_source = VideoSource::Test;
            else if (value == "none") options.video_source = VideoSource::Disabled;
            else {
                std::fprintf(stderr, "--video-source must be camera, test or none\n");
                return false;
            }
        } else if (name == "--lidar-source") {
            if (value == "real") options.lidar.source = LidarSource::Device;
            else if (value == "sim") options.lidar.source = LidarSource::Simulated;
            else if (value == "none") options.lidar.source = LidarSource::Disabled;
            else {
                std::fprintf(stderr, "--lidar-source must be real, sim or none\n");
                return false;
            }
        } else if (name == "--inspection-distance-cm") {
            if (!integerOption(name, value, 10, 300, number)) return false;
            options.inspection_distance_m = static_cast<float>(number) / 100.0f;
        } else if (name == "--lidar-device") {
            if (value.empty()) return false;
            options.lidar.device = value;
        } else if (name == "--lidar-front-offset") {
            if (!integerOption(name, value, -359, 359, number)) return false;
            options.lidar.front_offset_deg = static_cast<float>(number);
        } else if (name == "--robot-front-mm" || name == "--robot-back-mm" || name == "--robot-half-width-mm") {
            if (!integerOption(name, value, 10, 1000, number)) return false;
            const float metres = static_cast<float>(number) / 1000.0f;
            if (name == "--robot-front-mm") options.lidar.footprint.front_m = metres;
            else if (name == "--robot-back-mm") options.lidar.footprint.back_m = metres;
            else options.lidar.footprint.half_width_m = metres;
        } else if (name == "--stop-clearance") {
            if (!integerOption(name, value, 100, 1000, options.lidar.stop_clearance_mm)) return false;
        } else if (name == "--obstacle-deceleration") {
            if (!integerOption(name, value, 50, 10000, number)) return false;
            options.lidar.zone.deceleration_mm_s2 = static_cast<float>(number);
        } else if (name == "--lidar-period") {
            if (!integerOption(name, value, 10, 1000, options.lidar.period_ms)) return false;
        } else if (name == "--lidar-max-age") {
            if (!integerOption(name, value, 10, 10000, options.lidar.max_age_ms)) return false;
        } else if (name == "--lidar-sector-range") {
            if (!integerOption(name, value, 200, 12000, options.lidar.sector_range_mm)) return false;
        } else if (name == "--obstacle-red") {
            if (!integerOption(name, value, 10, 10000, number)) return false;
            options.lidar.zone.red_base_mm = static_cast<float>(number);
        } else if (name == "--obstacle-red-max") {
            if (!integerOption(name, value, 10, 10000, number)) return false;
            options.lidar.zone.red_max_mm = static_cast<float>(number);
        } else if (name == "--obstacle-yellow-margin") {
            if (!integerOption(name, value, 10, 10000, number)) return false;
            options.lidar.zone.yellow_margin_mm = static_cast<float>(number);
        } else if (name == "--obstacle-lookahead") {
            // Milliseconds on the command line; seconds in the policy.
            if (!integerOption(name, value, 0, 5000, number)) return false;
            options.lidar.zone.lookahead_s = static_cast<float>(number) / 1000.0f;
        } else if (name == "--obstacle-max-speed") {
            if (!integerOption(name, value, 50, 5000, number)) return false;
            options.lidar.zone.max_speed_mm_s = static_cast<float>(number);
        } else if (name == "--slam-min-score" || name == "--explore-speed" ||
                   name == "--robot-radius" || name == "--obstacle-margin") {
            // Taken as whole percent / centimetres so the existing integer
            // parser does the range checking; adding a float parser for three
            // options would be a second way to get bounds wrong.
            if (!integerOption(name, value, 5, 100, number)) return false;
            const float fraction = static_cast<float>(number) / 100.0f;
            if (name == "--slam-min-score") {
                if (number > 90) {
                    std::fprintf(stderr, "--slam-min-score must be 5..90\n");
                    return false;
                }
                options.slam.min_score = fraction;
            } else if (name == "--explore-speed") {
                options.autonomy.speed = fraction;
            } else if (name == "--robot-radius") {
                options.autonomy.robot_radius_m = fraction;
                radius_set = true;
            } else {
                options.autonomy.obstacle_margin_m = fraction;
            }
        } else if (name == "--log-dir") {
            if (value.empty()) {
                std::fprintf(stderr, "--log-dir must not be empty\n");
                return false;
            }
            options.log_dir = value;
        } else if (name == "--log-max-mb") {
            if (!integerOption(name, value, 0, 1000000, options.log_max_mb)) return false;
        } else if (name == "--camera") {
            if (!integerOption(name, value, 0, 255, options.camera_index)) return false;
        } else if (name == "--width") {
            if (!integerOption(name, value, 16, 1920, options.width)) return false;
        } else if (name == "--height") {
            if (!integerOption(name, value, 16, 1080, options.height)) return false;
        } else if (name == "--fps") {
            if (!integerOption(name, value, 1, 30, options.framerate)) return false;
        } else if (name == "--bitrate") {
            if (!integerOption(name, value, 100000, 25000000, options.bitrate)) return false;
        } else if (name == "--drive-uart-device") {
            if (value.empty()) {
                std::fprintf(stderr, "--drive-uart-device must not be empty\n");
                return false;
            }
            options.drive_uart.device = value;
        } else if (name == "--drive-uart-baud") {
            if (!integerOption(name, value, 9600, 230400, number)) return false;
            if (!validDriveBaud(number)) {
                std::fprintf(stderr, "--drive-uart-baud must be 9600, 19200, 38400, 57600, 115200 or 230400\n");
                return false;
            }
            options.drive_uart.baud = number;
        } else if (name == "--servo-pwm-chip") {
            const std::string prefix = "/sys/class/pwm/pwmchip";
            if (value.compare(0, prefix.size(), prefix) != 0 || value.size() == prefix.size() ||
                value.find_first_not_of("0123456789", prefix.size()) != std::string::npos) {
                std::fprintf(stderr, "--servo-pwm-chip must be /sys/class/pwm/pwmchipN\n");
                return false;
            }
            options.servos.pwm_chip = value;
        } else if (name == "--pitch-channel" || name == "--yaw-channel") {
            auto& axis = name == "--pitch-channel" ? options.servos.pitch : options.servos.yaw;
            if (!integerOption(name, value, 0, 1, axis.channel)) return false;
        } else if (name == "--pitch-min-us" || name == "--pitch-center-us" ||
                   name == "--pitch-max-us" || name == "--yaw-min-us" ||
                   name == "--yaw-center-us" || name == "--yaw-max-us") {
            if (!integerOption(name, value, 500, 2500, number)) return false;
            auto& axis = name.compare(0, 8, "--pitch-") == 0 ? options.servos.pitch : options.servos.yaw;
            if (name.find("-min-us") != std::string::npos) axis.min_us = number;
            else if (name.find("-center-us") != std::string::npos) axis.center_us = number;
            else axis.max_us = number;
        } else {
            std::fprintf(stderr, "Unknown option %s (use --help)\n", name.c_str());
            return false;
        }
    }
    if (options.command_port == options.telemetry_port ||
        options.command_port == options.map_port ||
        options.telemetry_port == options.map_port) {
        std::fprintf(stderr, "Command, telemetry and map TCP ports must all be different\n");
        return false;
    }
    if (options.width % 2 != 0 || options.height % 2 != 0) {
        std::fprintf(stderr, "H264 width and height must both be even\n");
        return false;
    }
    if (!validServoAxis(options.servos.pitch) || !validServoAxis(options.servos.yaw)) {
        std::fprintf(stderr, "Each servo needs 500 <= min-us < center-us < max-us <= 2500\n");
        return false;
    }
    if (!validLidarOptions(options.lidar)) {
        std::fprintf(stderr,
                     "Lidar needs 0 < --obstacle-red <= --obstacle-red-max, a positive "
                     "--obstacle-yellow-margin, --lidar-max-age >= --lidar-period and "
                     "--lidar-sector-range >= --obstacle-red-max + --obstacle-yellow-margin\n");
        return false;
    }
    if (options.simulate_light && options.lidar.source != LidarSource::Simulated) return false;
    if (options.drive_uart.enabled && (options.lidar.source != LidarSource::Device ||
                                      !options.lidar.enforce)) {
        std::fprintf(stderr, "Hardware drive requires "
            "real lidar and enforced obstacle protection.\n");
        return false;
    }
    options.autonomy.robot_radius_m = std::max(radius_set ? options.autonomy.robot_radius_m : 0.0f,
        options.lidar.footprint.radiusM());
    if (options.drive_uart.enabled) options.drive_uart.imu_telemetry = !imu_disabled;
    auto& zone = options.lidar.zone;
    if (options.drive_uart.enabled)
        options.slam.max_translation_speed_mps =
            zone.max_speed_mm_s * tuning::slam::hardware_speed_factor / 1000.0f;
    zone.red_base_mm = std::max(zone.red_base_mm,
        static_cast<float>(options.lidar.stop_clearance_mm));
    zone.lookahead_s = std::max(zone.lookahead_s,
        static_cast<float>(options.lidar.max_age_ms) / 1000.0f + tuning::safety::reaction_margin_s);
    // A clamp may not conceal an insufficient stopping distance at full speed.
    const float required = zone.red_base_mm + zone.lookahead_s * zone.max_speed_mm_s +
        zone.max_speed_mm_s * zone.max_speed_mm_s / (2.0f * zone.deceleration_mm_s2);
    if (zone.red_max_mm < required || !validLidarOptions(options.lidar)) {
        std::fprintf(stderr, "Braking needs --obstacle-red-max >= %.0f mm and "
            "--lidar-sector-range >= red-max + yellow-margin.\n", std::ceil(required));
        return false;
    }
    // Route outside the stopping envelope with an allowance for grid quantisation.
    const float red_m = thresholdsFor(zone, options.autonomy.speed * zone.max_speed_mm_s).red_mm / 1000.0f;
    options.autonomy.obstacle_margin_m = std::max(options.autonomy.obstacle_margin_m,
        red_m + tuning::planner::inflation_extra_cells * OccupancyGrid::kResolution);
    if (options.servos.pitch.channel == options.servos.yaw.channel) {
        std::fprintf(stderr, "Pitch and yaw must use different PWM channels\n");
        return false;
    }
    if (options.drive_uart.imu_telemetry && !options.drive_uart.enabled) {
        std::fprintf(stderr, "--imu-uart requires --drive-uart\n");
        return false;
    }
#ifdef _WIN32
    if (options.drive_uart.enabled) {
        std::fprintf(stderr, "--drive-uart is supported on the Raspberry Pi Linux server only\n");
        return false;
    }
    if (options.servos.enabled) {
        std::fprintf(stderr, "--servos is supported on the Raspberry Pi Linux server only\n");
        return false;
    }
#endif
    return true;
}
