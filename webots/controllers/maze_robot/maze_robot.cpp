#include "systems/rpi/link/socket_utils.h"

#include <webots/camera.h>
#include <webots/compass.h>
#include <webots/display.h>
#include <webots/distance_sensor.h>
#include <webots/gyro.h>
#include <webots/keyboard.h>
#include <webots/lidar.h>
#include <webots/light_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

#include <array>
#include <cstring>
#include <cstdio>
#include <limits>

#include "control/auto/slam.h"
#include "control/auto/inspection.h"
#include "control/auto/return_route.h"
#include "control/safety/pivot_clearance.h"
#include "systems/rpi/drive/drive_controller.h"
#include "systems/rpi/lidar/scan_processing.h"
#include "straight_clearance.h"

namespace {
using Direction = proto::Direction;
using Clock = imu::Clock;
constexpr float pi = static_cast<float>(imu::kPi);
constexpr float wheel_radius = 0.032f;
constexpr float max_speed = 0.23f;
constexpr float half_track_m = 0.1005f;
constexpr int lidar_period = 100;
constexpr RobotFootprint hull{0.114f, 0.114f, 0.114f};
constexpr proto::DriveCommand stop{Direction::STOP, 0};
const auto simulation_epoch = Clock::time_point{} + std::chrono::seconds(1);

Clock::time_point simStamp(double seconds) {
    return simulation_epoch + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(seconds));
}

bool moving(proto::DriveCommand command) {
    return command.direction != Direction::STOP && command.speed > 0;
}

struct Beam {
    float angle;
    uint16_t distance;
    uint8_t intensity;
    uint64_t stamp;
};

lidar_processing::Result readScan(WbDeviceTag lidar, double time) {
    const int count = wb_lidar_get_number_of_points(lidar);
    const auto* cloud = wb_lidar_get_point_cloud(lidar);
    std::vector<Beam> beams;
    beams.reserve(static_cast<size_t>(count));
    auto oldest = simStamp(time);
    for (int i = 0; cloud && i < count; ++i) {
        const auto& ray = cloud[i];
        const float range = std::hypot(ray.x, ray.y);
        if (!std::isfinite(range) || range < .03f || range > 8.01f ||
            !std::isfinite(ray.time) || ray.time <= 0.0 ||
            ray.time < time - .16 || ray.time > time + .001) continue;
        const auto stamp = simStamp(std::min(time, static_cast<double>(ray.time)));
        oldest = std::min(oldest, stamp);
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            stamp.time_since_epoch()).count();
        beams.push_back({-std::atan2(ray.y, ray.x) * 180.0f / pi,
                         static_cast<uint16_t>(std::lround(range * 1000)), 255,
                         static_cast<uint64_t>(ns)});
    }
    auto scan = lidar_processing::convert(beams, 1500, 0, false, hull);
    scan.scan.stamp = oldest;
    return scan;
}

imu::Sample readImu(WbDeviceTag gyro, WbDeviceTag compass, double time) {
    imu::Sample sample;
    sample.millis = static_cast<uint32_t>(std::llround(time * 1000));
    sample.gyro_mdps = static_cast<int32_t>(std::lround(wb_gyro_get_values(gyro)[2] * 180000 / imu::kPi));
    // Webots Compass gives the north unit vector. Model a 50 uT field.
    const auto* north = wb_compass_get_values(compass);
    sample.has_magnetic_field = true;
    sample.magnetic = {static_cast<int32_t>(std::lround(north[0] * 50000)),
                       static_cast<int32_t>(std::lround(north[1] * 50000)),
                       static_cast<int32_t>(std::lround(north[2] * 50000))};
    return sample;
}

class CommandLinkDemo {
public:
    bool cut(double time, const Pose2D& pose, bool ready) {
        const auto origin = route_.goal();
        if (!connected_ || !ready || !route_.available() ||
            std::hypot(pose.x-origin.x, pose.y-origin.y) < .20f)
            return false;
        connected_ = false;
        lost_at_ = time;
        return true;
    }

    bool reconnect() {
        if (connected_) return false;
        connected_ = true;
        returning_ = false;
        route_.clear();
        return true;
    }

    void observe(const Pose2D& pose) { if (connected_) route_.observe(pose); }
    void resetRoute() { route_.clear(); }

    proto::DriveCommand request(Pose2D pose, bool tracking, double time) {
        if (connected_ || !tracking || time - lost_at_ < .5) return stop;
        if (!returning_) {
            route_.start();
            returning_ = true;
        }
        return route_.step(pose, .33f);
    }

    bool connected() const { return connected_; }
    bool waiting(double time) const { return !connected_ && time - lost_at_ < .5; }
    bool returning() const { return !connected_ && returning_; }
    bool atStart() const { return returning() && route_.finished(); }
    const char* status(double time, bool tracking) const {
        if (connected_) return "LINK OK";
        if (waiting(time)) return "LINK LOST   /   500 ms watchdog";
        if (!tracking) return "LINK LOST   /   localization unavailable";
        if (atStart()) return "LINK LOST   /   waiting for coverage";
        return "LINK LOST   /   retracing SLAM route";
    }

private:
    ReturnRoute route_;
    bool connected_ = true;
    bool returning_ = false;
    double lost_at_ = 0;
};

struct Sensors {
    double sonar_cm = 0;
    int light = 0;
    size_t rays = 0;
};

constexpr float inspection_speed = .36f;

const char* inspectionStatus(Inspection::Phase phase) {
    switch (phase) {
        case Inspection::Phase::Outbound: return "INSPECT OFFLINE / outbound";
        case Inspection::Phase::Settling: return "INSPECT OFFLINE / stopped";
        case Inspection::Phase::Measure: return "INSPECT OFFLINE / measuring light";
        case Inspection::Phase::Turn: return "INSPECT OFFLINE / turning around";
        case Inspection::Phase::Home: return "INSPECT OFFLINE / returning";
        case Inspection::Phase::Done: return "INSPECTION COMPLETE";
    }
    return "";
}

void drawDashboard(WbDeviceTag display, WbDeviceTag camera, const Slam& slam,
                   const std::vector<Pose2D>& trail, const CommandLinkDemo& link,
                   const Sensors& sensors, double time, bool tracking, bool assisted,
                   bool blocked, double position_error, int marks, const char* mission_status,
                   int distance_cm, int measured_light) {
    constexpr int width = 416, height = 578, scale = 91;
    constexpr int top = 255, bottom = 531;
    const auto xPixel = [](float x) { return 39 + static_cast<int>(std::lround(x * scale)); };
    const auto yPixel = [](float y) { return 507 - static_cast<int>(std::lround(y * scale * .76)); };
    const auto line = [&](int x, int y, const char* str, int color = 0xffffff) {
        wb_display_set_color(display, color);
        wb_display_draw_text(display, str, x, y);
    };
    wb_display_set_color(display, 0x182331);
    wb_display_fill_rectangle(display, 0, 0, width, height);
    line(12, 9, "FRONT CAMERA", 0x94adc4);
    char text[120];
    if (measured_light < 0)
        std::snprintf(text, sizeof text, "E: inspect %d cm", distance_cm);
    else
        std::snprintf(text, sizeof text, "E: %d cm  |  Sample: %d", distance_cm, measured_light);
    line(206, 9, text, 0x94adc4);
    if (const auto* image = wb_camera_get_image(camera)) {
        auto frame = wb_display_image_new(display, wb_camera_get_width(camera),
            wb_camera_get_height(camera), image, WB_IMAGE_BGRA);
        if (frame) {
            wb_display_image_paste(display, frame, 12, 32, false);
            wb_display_image_delete(display, frame);
        }
    }
    line(12, 241, assisted ? "SLAM: LiDAR + IMU" : "SLAM: LiDAR", 0x94adc4);
    constexpr int cells = 44;
    for (int y = OccupancyGrid::kCells / 2 - 7; y < OccupancyGrid::kCells / 2 + cells; ++y) {
        for (int x = OccupancyGrid::kCells / 2 - 7; x < OccupancyGrid::kCells / 2 + cells; ++x) {
            const auto cell = slam.grid().cell(x, y);
            if (cell == Cell::Unknown) continue;
            float wx, wy;
            OccupancyGrid::toWorld(x, y, wx, wy);
            const int px = xPixel(wx - .05f), py = yPixel(wy + .05f);
            if (px < 0 || px >= width || py < top || py >= bottom-7) continue;
            wb_display_set_color(display, cell == Cell::Occupied ? 0x9caec0 : 0x344c61);
            wb_display_fill_rectangle(display, px, py, 9, 7);
        }
    }
    wb_display_set_color(display, 0x42d3b1);
    for (size_t i = 1; i < trail.size(); ++i)
        wb_display_draw_line(display, xPixel(trail[i-1].x), yPixel(trail[i-1].y),
                             xPixel(trail[i].x), yPixel(trail[i].y));
    const auto pose = slam.pose();
    const int x = xPixel(pose.x), y = yPixel(pose.y);
    wb_display_fill_oval(display, x, y, 4, 4);
    wb_display_draw_line(display, x, y, x + static_cast<int>(13 * std::cos(pose.theta)),
                         y - static_cast<int>(13 * std::sin(pose.theta)));
    wb_display_set_color(display, 0x182331);
    wb_display_fill_rectangle(display, 0, bottom, width, height-bottom);
    if (sensors.sonar_cm >= 199.9)
        std::snprintf(text, sizeof text, "Sonar: >2 m  |  Light: %d / 4095  |  Words: %d/7",
                      sensors.light, marks);
    else
        std::snprintf(text, sizeof text, "Sonar: %.0f cm  |  Light: %d / 4095  |  Words: %d/7",
                      sensors.sonar_cm, sensors.light, marks);
    line(12, bottom+4, text);
    line(12, bottom+23, mission_status ? mission_status :
         blocked ? "OBSTACLE STOP" : link.status(time, tracking),
         link.connected() && !blocked ? 0x42d3b1 : 0xffaf65);
    if (tracking) {
        std::snprintf(text, sizeof text, "Match %.2f   /   error %.1f cm",
                      slam.matchScore(), position_error * 100);
        line(201, 241, text, 0x94adc4);
    }
}

constexpr int sonarStopCm = 10;
bool sonarBlocks(proto::DriveCommand command, const Sensors& sensors) {
    return (command.direction == Direction::FORWARD ||
            command.direction == Direction::FORWARD_LEFT ||
            command.direction == Direction::FORWARD_RIGHT) &&
        sensors.sonar_cm > 0 && sensors.sonar_cm <= sonarStopCm;
}

enum class StopReason { Clear, Sonar, Lidar, Unknown };

bool isPivot(Direction direction) {
    return direction == Direction::LEFT || direction == Direction::RIGHT;
}

struct SafetyScan {
    LaserScan cloud;
    float yaw_since_scan_rad = 0.0f;
    float yaw_rate_rad_s = 0.0f;
};

StopReason stopReason(proto::DriveCommand command, ObstacleState& obstacles, const SafetyScan& scan,
                      const BrakingZone& zone, const Sensors& sensors, Clock::time_point stamp,
                      float extra_forward_m = 0) {
    if (!moving(command)) return StopReason::Clear;
    const auto sectors = obstacles.forCommand(command, zone, std::chrono::milliseconds(250), stamp);
    if (sonarBlocks(command, sensors)) return StopReason::Sonar;
    const unsigned driven = sectorsDrivenInto(command.direction);
    for (int s = 0; s < proto::SECTOR_COUNT; ++s)
        if ((driven & sectorBit(s)) && sectors[s] == proto::SectorStatus::Unknown)
            return StopReason::Unknown;
    if (isPivot(command.direction)) {
        constexpr float kTurnLookaheadS = .22f;
        constexpr float kTurnMarginMm = 12.0f;
        const float direction = command.direction == Direction::LEFT ? 1.0f : -1.0f;
        const float desired_rate = command.speed * max_speed / half_track_m;
        const float ahead = direction * kTurnLookaheadS *
            std::max(desired_rate, direction * scan.yaw_rate_rad_s);
        const float coast = direction * kTurnLookaheadS *
            std::min(0.0f, direction * scan.yaw_rate_rad_s);
        return pivotBlocked(scan.cloud, hull, scan.yaw_since_scan_rad + coast,
                            scan.yaw_since_scan_rad + ahead, kTurnMarginMm) ?
            StopReason::Lidar : StopReason::Clear;
    }
    if (command.direction == Direction::FORWARD || command.direction == Direction::BACKWARD) {
        const float braking_m = (thresholdsFor(zone, command.speed * zone.max_speed_mm_s).red_mm
                                  - zone.red_base_mm) / 1000;
        return straightBlocked(scan.cloud, sectors, command.direction, hull,
                               zone.red_base_mm / 1000, braking_m + extra_forward_m) ?
            StopReason::Lidar : StopReason::Clear;
    }
    return motionForbidden(command.direction, sectors) ? StopReason::Lidar : StopReason::Clear;
}

} // namespace

int main(int argc, char** argv) {
    const bool check_pivot = argc > 1 && std::strcmp(argv[1], "--check-pivot") == 0;
    const bool check_short = argc > 1 && std::strcmp(argv[1], "--check-short") == 0;
    const bool check_inspection = check_short ||
        (argc > 1 && std::strcmp(argv[1], "--check-inspection") == 0);
    const bool check = check_pivot || check_inspection ||
        (argc > 1 && std::strcmp(argv[1], "--check") == 0);
    const bool preview = argc > 1 && std::strcmp(argv[1], "--preview") == 0;
    const char* event_file = check ? "check-result.txt" : preview ? "preview-events.txt" : "maze-events.txt";
    std::FILE* report = std::fopen(event_file, "w");
    if (!report) report = stdout;
    std::FILE* csv = std::fopen(preview ? "preview-telemetry.csv" : "maze-telemetry.csv", "w");
    if (csv) std::fputs("sim_s,link,sonar_cm,light_raw,lidar_rays,front_mm,gyro_deg_s,"
                       "mag_x_nt,mag_y_nt,mag_z_nt,x_m,y_m,yaw_rad,match,tracking,blocked,words\n", csv);
    wb_robot_init();
    const int step = static_cast<int>(wb_robot_get_basic_time_step());
    const auto lidar = wb_robot_get_device("lidar");
    const auto gyro = wb_robot_get_device("gyro");
    const auto compass = wb_robot_get_device("compass");
    const auto camera = wb_robot_get_device("camera");
    const auto display = wb_robot_get_device("Robot dashboard");
    const auto sonar = wb_robot_get_device("front sonar");
    const auto light = wb_robot_get_device("Troyka light");
    const std::array<WbDeviceTag, 4> motors{wb_robot_get_device("left_front"),
        wb_robot_get_device("left_rear"), wb_robot_get_device("right_front"),
        wb_robot_get_device("right_rear")};
    wb_lidar_enable(lidar, lidar_period);
    wb_lidar_enable_point_cloud(lidar);
    wb_gyro_enable(gyro, step);
    wb_compass_enable(compass, step);
    wb_distance_sensor_enable(sonar, 50);
    wb_light_sensor_enable(light, 50);
    if (!check) wb_camera_enable(camera, 40);
    wb_keyboard_enable(step);
    wb_display_set_font(display, "Arial", 13, true);
    for (auto motor : motors) {
        wb_motor_set_position(motor, std::numeric_limits<double>::infinity());
        wb_motor_set_velocity(motor, 0);
    }
    auto* self = wb_supervisor_node_get_self();
    const auto* start = wb_supervisor_node_get_position(self);
    const double radio_x = start[0], radio_y = start[1];
    const auto* start_rotation = wb_supervisor_node_get_orientation(self);
    const double start_yaw = std::atan2(start_rotation[3], start_rotation[0]);
    double origin_x = radio_x, origin_y = radio_y, origin_yaw = start_yaw;
    BrakingZone zone;
    zone.max_speed_mm_s = max_speed * 1000;
    ObstacleState obstacles;
    imu::Orientation orientation;
    SlamOptions slam_options;
    slam_options.max_translation_speed_mps = max_speed * 1.3f;
    Slam slam(slam_options);
    CommandLinkDemo link;
    Sensors sensors;
    std::vector<Pose2D> trail;
    auto last_motion = simStamp(0);
    // Initial demo sends a forward command and drops it mid-corridor. Any
    // operator drive key switches to free manual operation for word spotting.
    bool auto_demo = !check_pivot && !check_inspection, demo_sent_loss = false, demo_finished = false;
    bool tracking = false, assisted = true, blocked = false;
    proto::DriveCommand allowed = stop;
    int ticks = 0, accepted = 0, scans = 0;
    std::array<bool, 7> readings_confirmed{};
    int marks = 0;
    double position_error = 0, worst_position_error = 0, last_front = 0;
    double loss_at = -1, first_reverse = -1;
    double max_return_distance = 0, sonar_min = 200, sonar_max = 0;
    int light_min = 4095, light_max = 0;
    SafetyScan safety_scan;
    bool pivot_front_blocked = false;
    bool pivot_turned = false;
    double pivot_drift_m = 0;
    Inspection inspection;
    int inspection_cm = 50;
    int measured_light = -1;
    double inspection_start = 0, inspection_x = 0, inspection_y = 0, inspection_yaw = 0;
    double farthest_inspection = 0, measured_at = -1;
    bool inspection_early = false, inspection_completed = false;
    bool inspection_blocked = false, turned = false;
    StopReason reason = StopReason::Clear;
    std::array<bool, 128> held{};

    const auto event = [report](double time, const char* message) {
        std::fprintf(report, "%.2f s  %s\n", time, message);
        std::fflush(report);
    };
    event(0, "Connected. B: cut link. E: offline inspection.");
    while (wb_robot_step(step) != -1) {
        ++ticks;
        const double time = wb_robot_get_time();
        const auto stamp = simStamp(time);
        const auto reading = readImu(gyro, compass, time);
        safety_scan.yaw_rate_rad_s = reading.gyro_mdps * (pi / 180000.0f);
        safety_scan.yaw_since_scan_rad += safety_scan.yaw_rate_rad_s * step / 1000.0f;
        orientation.publish({reading}, stamp, last_motion, 50);
        const auto* position = wb_supervisor_node_get_position(self);
        const auto* rotation = wb_supervisor_node_get_orientation(self);
        const double real_yaw = std::atan2(rotation[3], rotation[0]);
        const double distance_from_start = std::hypot(position[0]-radio_x, position[1]-radio_y);
        sensors.sonar_cm = wb_distance_sensor_get_value(sonar);
        sensors.light = static_cast<int>(std::lround(wb_light_sensor_get_value(light)));
        if (time > .3) {
            sonar_min = std::min(sonar_min, sensors.sonar_cm);
            sonar_max = std::max(sonar_max, sensors.sonar_cm);
            light_min = std::min(light_min, sensors.light);
            light_max = std::max(light_max, sensors.light);
        }

        if (ticks % (lidar_period / step) == 0) {
            auto scan = readScan(lidar, time);
            sensors.rays = scan.scan.points.size();
            last_front = distanceAt(scan.distances, proto::SECTOR_FORWARD);
            obstacles.update(scan.distances, zone, allowed.speed * zone.max_speed_mm_s,
                             allowed.direction, scan.scan.stamp, &scan.turn_distances);
            const bool stationary = scan.scan.stamp - last_motion > std::chrono::milliseconds(400);
            const auto headings = orientation.recent(stamp);
            tracking = slam.updateWithImu(scan.scan, assisted ? headings : std::vector<imu::Heading>{}, stationary);
            ++scans;
            if (tracking) {
                ++accepted;
                const auto pose = slam.pose();
                if (inspection.finished()) link.observe(pose);
                if (trail.empty() || std::hypot(pose.x-trail.back().x, pose.y-trail.back().y) > .035f) {
                    if (trail.size() == 2000) trail.erase(trail.begin());
                    trail.push_back(pose);
                }
                const double dx = position[0]-origin_x, dy = position[1]-origin_y;
                position_error = std::hypot(pose.x - (dx*std::cos(origin_yaw) + dy*std::sin(origin_yaw)),
                                            pose.y - (-dx*std::sin(origin_yaw) + dy*std::cos(origin_yaw)));
                worst_position_error = std::max(worst_position_error, position_error);
            }
            safety_scan.cloud = std::move(scan.scan);
            safety_scan.yaw_since_scan_rad = 0.0f;
            // Obstacle points are acquired throughout a rotation. Express
            // completed rays in the current heading before checking the
            // chassis corridor. Update age still comes from the oldest ray.
            if (const auto latest = imu::headingAt(headings, stamp)) {
                for (auto& point : safety_scan.cloud.points) {
                    if (const auto at = imu::headingAt(headings, point.stamp);
                        at && at->segment == latest->segment) {
                        const double angle = at->radians - latest->radians;
                        const float x = point.x, y = point.y;
                        point.x = static_cast<float>(std::cos(angle)*x - std::sin(angle)*y);
                        point.y = static_cast<float>(std::sin(angle)*x + std::cos(angle)*y);
                    }
                }
            }
            if (csv) {
                const auto estimate = slam.pose();
                std::fprintf(csv, "%.2f,%s,%.1f,%d,%zu,%.0f,%.3f,%ld,%ld,%ld,%.3f,%.3f,%.3f,%.3f,%d,%d,%d\n",
                    time, !inspection.finished() ? "inspection_offline" :
                        link.connected() ? "online" : link.waiting(time) ? "lost" : "return",
                    sensors.sonar_cm, sensors.light, sensors.rays, last_front, reading.gyro_mdps / 1000.0,
                    static_cast<long>(reading.magnetic.x), static_cast<long>(reading.magnetic.y),
                    static_cast<long>(reading.magnetic.z), estimate.x, estimate.y, estimate.theta,
                    slam.matchScore(), tracking, blocked, marks);
                std::fflush(csv);
            }
        }

        const auto cut = [&] {
            if (link.cut(time, slam.pose(), tracking)) {
                loss_at = time;
                first_reverse = -1;
                max_return_distance = distance_from_start;
                event(time, "LINK LOST. Operator commands suppressed.");
                return true;
            }
            event(time, "Link test needs a tracked route of at least 20 cm.");
            return false;
        };
        const auto startInspection = [&] {
            if (!tracking || !link.connected() || moving(allowed) ||
                stamp-last_motion < std::chrono::milliseconds(400)) {
                event(time, "Inspection needs a stopped robot, valid map and a live command link.");
                return;
            }
            auto_demo = false;
            inspection.start(slam.pose(), stamp, inspection_cm / 100.0f, .14f);
            inspection_start = time;
            inspection_x = position[0];
            inspection_y = position[1];
            inspection_yaw = real_yaw;
            farthest_inspection = 0;
            measured_light = -1;
            measured_at = -1;
            inspection_early = inspection_completed = inspection_blocked = turned = false;
            event(time, "INSPECTION started. Simulated command link suspended.");
        };
        if (check_inspection && inspection_start == 0 && time > .65) startInspection();
        proto::DriveCommand manual = stop;
        std::array<bool, 128> pressed{};
        for (int key = wb_keyboard_get_key(); key != -1; key = wb_keyboard_get_key()) {
            const bool edge = key >= 0 && key < static_cast<int>(held.size()) && !held[key] && !pressed[key];
            if (key >= 0 && key < static_cast<int>(held.size())) pressed[key] = true;
            switch (key) {
                case 'W': case WB_KEYBOARD_UP: manual = {Direction::FORWARD, .36f}; break;
                case 'S': case WB_KEYBOARD_DOWN: manual = {Direction::BACKWARD, .36f}; break;
                case 'A': case WB_KEYBOARD_LEFT: manual = {Direction::LEFT, .40f}; break;
                case 'D': case WB_KEYBOARD_RIGHT: manual = {Direction::RIGHT, .40f}; break;
                case ' ':
                    auto_demo = false;
                    if (edge && !inspection.finished()) {
                        // Local simulator emergency stop, available even with
                        // the simulated radio disconnected.
                        inspection = Inspection{};
                        event(time, "INSPECTION canceled at simulator.");
                    }
                    break;
                case 'E': if (edge && inspection.finished()) startInspection(); break;
                case '[': if (edge && inspection.finished()) inspection_cm = std::max(10, inspection_cm-10); break;
                case ']': if (edge && inspection.finished()) inspection_cm = std::min(100, inspection_cm+10); break;
                case 'B': if (edge && inspection.finished()) { auto_demo = false; cut(); } break;
                case 'N':
                    if (edge && inspection.finished()) {
                        auto_demo = false;
                        if (link.reconnect()) event(time, "LINK RESTORED by operator. Return canceled.");
                    }
                    break;
                case 'R':
                    if (edge && inspection.finished() && link.connected() && !moving(allowed)) {
                        auto_demo = false;
                        slam.reset();
                        link.resetRoute();
                        trail.clear();
                        tracking = false;
                        origin_x = position[0]; origin_y = position[1]; origin_yaw = real_yaw;
                        event(time, "SLAM reset at current pose.");
                    }
                    break;
                case '1': case '2': case '3': case '4': case '5': case '6': case '7': {
                    const size_t index = static_cast<size_t>(key - '1');
                    if (!link.connected() || !inspection.finished() || moving(allowed) ||
                        readings_confirmed[index]) break;
                    readings_confirmed[index] = true;
                    ++marks;
                    std::fprintf(report, "%.2f s  Operator confirmed sticker %zu (%d/7). Light %d, sonar %.1f cm\n",
                                 time, index+1, marks, sensors.light, sensors.sonar_cm);
                    std::fflush(report);
                    break;
                }
                case 'I': assisted = true; break;
                case 'L': assisted = false; break;
                default: break;
            }
        }
        held = pressed;
        if (moving(manual)) auto_demo = false;
        if (auto_demo && !demo_sent_loss && time > 1 && slam.pose().x >= .57f) {
            demo_sent_loss = cut();
        }

        // This is the simulated coverage zone around the start. Only the
        // radio environment can see ground truth; ReturnRoute follows SLAM.
        if (!link.connected() && time-loss_at > .8 && distance_from_start < .14) {
            link.reconnect();
            demo_finished = true;
            auto_demo = false;
            char detail[220];
            std::snprintf(detail, sizeof detail,
                "LINK RESTORED in start zone. Return %.2f m, residual %.2f m, first reverse %.2f s after loss."
                " Scans %d/%d, max map error %.3f m, sonar %.1f..%.1f cm, light %d..%d.",
                max_return_distance, distance_from_start, first_reverse-loss_at, accepted, scans,
                worst_position_error, sonar_min, sonar_max, light_min, light_max);
            event(time, detail);
            if (check) {
                const bool pass = demo_sent_loss && first_reverse >= loss_at + .49 &&
                    max_return_distance > .48 && sonar_min < 195 && sonar_max-sonar_min > 30 &&
                    light_max > light_min && accepted > 9 * scans / 10;
                event(time, pass ? "PASS" : "FAIL");
                wb_supervisor_simulation_quit(pass ? 0 : 2);
            }
            manual = stop;
        }

        auto wanted = !link.connected() ? link.request(slam.pose(), tracking, time) :
            auto_demo && time > .6 && !demo_sent_loss ? proto::DriveCommand{Direction::FORWARD, .40f} : manual;
        if (check_pivot && time > .7) {
            const double yaw = std::abs(std::remainder(real_yaw - start_yaw, 2 * imu::kPi));
            if (!pivot_turned) pivot_drift_m = std::max(pivot_drift_m, distance_from_start);
            if (time < 1.2) {
                wanted = {Direction::FORWARD, .36f};
            } else if (!pivot_turned && yaw < 3.0) {
                wanted = {Direction::LEFT, .40f};
            } else {
                if (!pivot_turned) {
                    if (pivot_drift_m > .08) {
                        event(time, "FAIL: pivot drift exceeded 8 cm");
                        wb_supervisor_simulation_quit(2);
                        break;
                    }
                    pivot_turned = true;
                }
                wanted = {Direction::FORWARD, .36f};
                if (position[0] < radio_x - .20) {
                    char detail[110];
                    std::snprintf(detail, sizeof detail,
                        "PIVOT reached 172 degrees. Drift %.1f cm. Robot drove away from the wall.",
                        pivot_drift_m * 100);
                    event(time, detail);
                    event(time, pivot_front_blocked ? "PASS" : "FAIL: front stop did not engage");
                    wb_supervisor_simulation_quit(pivot_front_blocked ? 0 : 2);
                    break;
                }
            }
        }
        if (!inspection.finished()) {
            wanted = stop;
            const auto prior_phase = inspection.phase();
            const auto pose = slam.pose();
            const double excursion = std::hypot(position[0]-inspection_x, position[1]-inspection_y);
            farthest_inspection = std::max(farthest_inspection, excursion);
            if (tracking) {
                // Reserve forward space for the corners when pivoting. The
                // regular turn gate still checks the full swept footprint.
                const float turn_margin = hull.radiusM() - hull.front_m + .035f;
                const auto ahead = prior_phase == Inspection::Phase::Outbound ?
                    stopReason({Direction::FORWARD, inspection_speed}, obstacles, safety_scan,
                               zone, sensors, stamp, turn_margin) : StopReason::Clear;
                const bool ahead_blocked = ahead == StopReason::Lidar || ahead == StopReason::Sonar;
                if (prior_phase == Inspection::Phase::Measure && measured_light < 0 &&
                    time - inspection_start > .1 && !moving(allowed)) {
                    measured_light = sensors.light;
                    measured_at = time;
                    char detail[110];
                    std::snprintf(detail, sizeof detail, "INSPECTION light %d/4095, sonar %.1f cm, %.2f m from launch.",
                                  measured_light, sensors.sonar_cm, excursion);
                    event(time, detail);
                }
                if (ahead != StopReason::Unknown)
                    wanted = inspection.step(pose, stamp, inspection_speed, ahead_blocked, measured_light >= 0);
                if (prior_phase == Inspection::Phase::Outbound && ahead_blocked &&
                    inspection.phase() != prior_phase) {
                    inspection_early = true;
                    event(time, "INSPECTION reached LiDAR or sonar limit before requested distance.");
                }
                if (inspection.phase() == Inspection::Phase::Home) {
                    turned = turned || std::abs(std::remainder(real_yaw - inspection_yaw, 2*imu::kPi)) > 2.7;
                }
                if (inspection.finished()) {
                    inspection_completed = true;
                    char detail[220];
                    std::snprintf(detail, sizeof detail,
                        "INSPECTION complete. Outbound %.3f m, start error %.3f m, light %d, early stop %d, turned %d.",
                        farthest_inspection, excursion, measured_light, inspection_early, turned);
                    event(time, detail);
                    link.resetRoute();
                    if (check_inspection) {
                        const bool distance_ok = check_short ? farthest_inspection > .06 && farthest_inspection < .46 :
                            farthest_inspection > .38 && farthest_inspection < .62;
                        const bool pass = distance_ok && inspection_early == check_short &&
                            excursion < .15 && measured_at > 0 && turned;
                        event(time, pass ? "PASS" : "FAIL");
                        wb_supervisor_simulation_quit(pass ? 0 : 2);
                        break;
                    }
                }
            }
            if (time - inspection_start > 40) {
                inspection = Inspection{};
                event(time, "INSPECTION stopped: timed out before return.");
                wanted = stop;
            }
        }
        reason = stopReason(wanted, obstacles, safety_scan, zone, sensors, stamp);
        if (reason == StopReason::Lidar && (wanted.direction == Direction::FORWARD ||
                                           wanted.direction == Direction::BACKWARD) &&
            wanted.speed > .18f) {
            // Crawl when only the speed-dependent braking margin is occupied.
            const proto::DriveCommand slow{wanted.direction, .18f};
            if (stopReason(slow, obstacles, safety_scan, zone, sensors, stamp) == StopReason::Clear) {
                wanted = slow;
                reason = StopReason::Clear;
            }
        }
        allowed = reason == StopReason::Clear ? wanted : stop;
        if (link.returning() && moving(allowed) && first_reverse < 0) {
            first_reverse = time;
            event(time, "RETURN began. Using recorded SLAM positions.");
        }
        if (!link.connected()) max_return_distance = std::max(max_return_distance, distance_from_start);
        blocked = moving(wanted) && !moving(allowed);
        if (check_pivot && time < 1.2 && wanted.direction == Direction::FORWARD)
            pivot_front_blocked = pivot_front_blocked ||
                (blocked && (reason == StopReason::Lidar || reason == StopReason::Sonar));
        inspection_blocked = !inspection.finished() && blocked;
        if (moving(allowed)) last_motion = stamp;
        const auto power = driveWheelPower(allowed);
        for (size_t i = 0; i < motors.size(); ++i)
            wb_motor_set_velocity(motors[i], (i < 2 ? power.left : power.right) * max_speed / (100 * wheel_radius));

        if (!check && ticks % 10 == 0) {
            const char* mission_status = !inspection.finished() ?
                (!tracking ? "INSPECT OFFLINE / waiting for SLAM" :
                inspection_blocked ? "INSPECT OFFLINE / obstacle stop" : inspectionStatus(inspection.phase())) :
                inspection_completed && !moving(manual) ? inspectionStatus(Inspection::Phase::Done) : nullptr;
            drawDashboard(display, camera, slam, trail, link, sensors, time,
                          tracking, assisted, blocked, position_error, marks, mission_status, inspection_cm, measured_light);
            const char* blocked_status = reason == StopReason::Sonar ? "SONAR STOP" :
                reason == StopReason::Unknown ? "LIDAR STOP / missing scan coverage" :
                isPivot(wanted.direction) ? "LIDAR STOP / corner too close to wall" :
                "LIDAR STOP / obstacle in path";
            const char* status = mission_status ? mission_status : !link.connected() ? link.status(time, tracking) :
                blocked ? blocked_status : demo_finished ? "LINK RESTORED   /   find the words" :
                auto_demo ? "LINK TEST   /   driving out" : "MANUAL   /   read 7 words";
            wb_supervisor_set_label(0, status, .025, .02, .050,
                                    link.connected() && !blocked ? 0xaafee7 : 0xffaf65, 0, "Arial");
            wb_supervisor_set_label(1, "WASD: drive   E: inspect   [ / ]: distance   B / N: link   R: reset map   Space: stop",
                                    .025, .070, .033, 0xffffff, 0, "Arial");
        }
        if (preview && time > 8.5) {
            wb_supervisor_export_image("maze-preview.jpg", 95);
            wb_camera_save_image(camera, "camera-preview.jpg", 95);
            auto shot = wb_display_image_copy(display, 0, 0, 416, 578);
            wb_display_image_save(display, shot, "dashboard-preview.png");
            wb_display_image_delete(display, shot);
            wb_supervisor_simulation_quit(0);
            break;
        }
        if (check && time > (check_inspection ? 41 : 26)) {
            char detail[220];
            std::snprintf(detail, sizeof detail,
                "FAIL timeout. Actual x %.3f y %.3f. Estimated x %.3f y %.3f. Blocked %d."
                " Link %s. Sonar %.1f..%.1f cm, light %d..%d, scans %d/%d.",
                position[0], position[1], slam.pose().x, slam.pose().y, blocked,
                link.status(time, tracking), sonar_min, sonar_max, light_min, light_max, accepted, scans);
            event(time, detail);
            wb_supervisor_simulation_quit(3);
            break;
        }
    }
    wb_robot_cleanup();
    if (report != stdout) std::fclose(report);
    if (csv) std::fclose(csv);
}

