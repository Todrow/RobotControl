// Standalone SLAM test: a virtual room, a known trajectory, synthetic scans.
//   c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Icommon -Irobot
//       tests/test_slam.cpp robot/control/auto/slam.cpp -o /tmp/t && /tmp/t
//
// No robot, no lidar, no threads. The point is to check the thing that cannot be
// checked by reading the code: whether scan matching actually tracks the robot,
// or quietly drifts away. The trajectory is known exactly, so every estimate has
// a right answer to be compared against.
#include "control/auto/slam.h"

#include <cmath>
#include <algorithm>
#include <limits>
#include <cstdio>
#include <string>
#include <vector>

namespace {

constexpr float kPi = 3.14159265358979f;

struct Segment {
    float ax, ay, bx, by;
};

// A 6x4 m room with a box in it. The box matters: a bare rectangle looks the
// same from symmetric positions, and the matcher would have no way to tell two
// of them apart. Real rooms have furniture; a test room needs some too.
std::vector<Segment> room() {
    return {
        {-3.0f, -2.0f, 3.0f, -2.0f}, {3.0f, -2.0f, 3.0f, 2.0f},
        {3.0f, 2.0f, -3.0f, 2.0f},   {-3.0f, 2.0f, -3.0f, -2.0f},
        // Box near the right-hand wall.
        {1.2f, 0.3f, 1.6f, 0.3f},    {1.6f, 0.3f, 1.6f, 0.7f},
        {1.6f, 0.7f, 1.2f, 0.7f},    {1.2f, 0.7f, 1.2f, 0.3f},
    };
}

// Distance from `origin` along `angle` to the nearest wall, or -1 if the ray
// escapes (it cannot in a closed room, but the caller should not assume).
float castRay(const std::vector<Segment>& walls, float ox, float oy, float angle) {
    const float dx = std::cos(angle);
    const float dy = std::sin(angle);
    float nearest = -1.0f;
    for (const Segment& wall : walls) {
        const float ex = wall.bx - wall.ax;
        const float ey = wall.by - wall.ay;
        const float denominator = dx * ey - dy * ex;
        if (std::fabs(denominator) < 1e-9f) continue;  // parallel
        const float t = ((wall.ax - ox) * ey - (wall.ay - oy) * ex) / denominator;
        const float u = ((wall.ax - ox) * dy - (wall.ay - oy) * dx) / denominator;
        if (t <= 0.0f || u < 0.0f || u > 1.0f) continue;
        if (nearest < 0.0f || t < nearest) nearest = t;
    }
    return nearest;
}

// One revolution as the lidar would report it: 360 beams, robot frame,
// x forward and y left.
LaserScan scanAt(const std::vector<Segment>& walls, const Pose2D& pose) {
    LaserScan scan;
    scan.points.reserve(360);
    for (int degree = 0; degree < 360; ++degree) {
        const float bearing = static_cast<float>(degree) * kPi / 180.0f;
        const float range = castRay(walls, pose.x, pose.y, pose.theta + bearing);
        if (range <= 0.0f || range > 12.0f) continue;
        scan.points.push_back({range * std::cos(bearing), range * std::sin(bearing)});
    }
    scan.stamp = std::chrono::steady_clock::now();
    return scan;
}

int failures = 0;

void check(bool condition, const std::string& what) {
    if (condition) return;
    std::fprintf(stderr, "FAIL: %s\n", what.c_str());
    ++failures;
}

float wrap(float radians) {
    while (radians > kPi) radians -= 2.0f * kPi;
    while (radians < -kPi) radians += 2.0f * kPi;
    return radians;
}

}  // namespace

int main() {
    const std::vector<Segment> walls = room();
    SlamOptions options;
    Slam slam(options);

    // Straight run with a steady turn: 5 cm and 3 degrees per revolution is
    // about what this robot covers in one lidar period at exploration speed.
    Pose2D truth;
    std::vector<Pose2D> path;
    for (int step = 0; step < 40; ++step) {
        path.push_back(truth);
        truth.x += 0.05f * std::cos(truth.theta);
        truth.y += 0.05f * std::sin(truth.theta);
        truth.theta = wrap(truth.theta + 3.0f * kPi / 180.0f);
    }

    float worst_position = 0.0f;
    float worst_heading = 0.0f;
    int accepted = 0;
    auto spent = std::chrono::steady_clock::duration::zero();
    for (const Pose2D& pose : path) {
        const LaserScan scan = scanAt(walls, pose);
        const auto started = std::chrono::steady_clock::now();
        if (slam.update(scan)) ++accepted;
        spent += std::chrono::steady_clock::now() - started;
        const float dx = slam.pose().x - pose.x;
        const float dy = slam.pose().y - pose.y;
        worst_position = std::max(worst_position, std::sqrt(dx * dx + dy * dy));
        worst_heading =
            std::max(worst_heading, std::fabs(wrap(slam.pose().theta - pose.theta)));
    }

    const double per_scan_ms = std::chrono::duration<double, std::milli>(spent).count() /
                               static_cast<double>(path.size());
    std::printf("accepted %d/%zu scans, worst error: %.3f m, %.2f deg, %.1f ms/scan\n",
                accepted, path.size(), static_cast<double>(worst_position),
                static_cast<double>(worst_heading * 180.0f / kPi), per_scan_ms);
    // The lidar publishes every 100 ms. Matching has to fit well inside that
    // on a Raspberry Pi 4, which is several times slower than this desktop.
    check(per_scan_ms < 40.0, "one scan must match well inside the lidar period");

    check(accepted >= static_cast<int>(path.size()) - 2, "almost every scan should match");
    // One grid cell is 5 cm, so anything under ~2 cells is as good as this
    // representation can be.
    check(worst_position < 0.12f, "position must track the true trajectory");
    check(worst_heading < 5.0f * kPi / 180.0f, "heading must track the true trajectory");

    // Pivot through 90 degrees, adding 15 degrees of in-scan motion on each
    // revolution. Compare the same beams with and without usable IMU data.
    {
        using namespace std::chrono_literals;
        const auto start = imu::Clock::time_point{} + 10s;
        Slam lidar_only(options), assisted(options);
        auto reference = scanAt(walls, {});
        reference.stamp = start - 100ms;
        const std::vector<imu::Heading> initial{{reference.stamp, 0.0, 1}};
        check(lidar_only.update(reference) && assisted.updateWithImu(reference, initial, false),
              "both matchers start from the same stationary map");
        float error_without = 0, error_with = 0;
        for (int i = 0; i < 6; ++i) {
            LaserScan scan;
            scan.stamp = start + 100ms * i;
            const float theta = i * 15 * kPi / 180;
            std::vector<imu::Heading> headings;
            for (int ms = 0; ms <= 100; ms += 10)
                headings.push_back({scan.stamp + 1ms * ms, theta + ms * kPi / 1200, 1});
            for (int ray = 0; ray < 360; ++ray) {
                const float bearing = -ray * kPi / 180;
                const auto t = std::chrono::microseconds(100000 * ray / 360);
                const float rotation = static_cast<float>(t.count()) * kPi / 1200000;
                const float range = castRay(walls, 0, 0, theta + rotation + bearing);
                if (range > 0) scan.points.push_back({range * std::cos(bearing),
                    range * std::sin(bearing), scan.stamp + t});
            }
            check(lidar_only.update(scan), "lidar-only matcher accepts turning scan");
            check(assisted.updateWithImu(scan, headings, false), "IMU-assisted matcher accepts turning scan");
            error_without += std::abs(wrap(lidar_only.pose().theta - theta));
            error_with += std::abs(wrap(assisted.pose().theta - theta));
        }
        std::printf("pivot mean yaw error: lidar %.2f deg, IMU %.2f deg\n",
                    static_cast<double>(error_without * 30 / kPi),
                    static_cast<double>(error_with * 30 / kPi));
        check(error_with < error_without * .6f && error_with / 6 < 3*kPi/180,
              "timestamped rotation compensation improves yaw accuracy on the same scan stream");
        check(assisted.updateWithImu(scanAt(walls, {0, 0, 1.5f}), {}, false),
              "lidar-only matching resumes when the IMU stream disappears");
    }

    // The map has to be usable, not merely present: walls solid, middle open,
    // and the far side of a wall never invented as free space.
    const OccupancyGrid& grid = slam.grid();
    int wall_cx = 0, wall_cy = 0, open_cx = 0, open_cy = 0, outside_cx = 0, outside_cy = 0;
    OccupancyGrid::toCell(3.0f, 0.0f, wall_cx, wall_cy);
    OccupancyGrid::toCell(0.0f, 0.0f, open_cx, open_cy);
    OccupancyGrid::toCell(4.0f, 0.0f, outside_cx, outside_cy);
    check(grid.cell(wall_cx, wall_cy) == Cell::Occupied, "the right-hand wall must be occupied");
    check(grid.cell(open_cx, open_cy) == Cell::Free, "the middle of the room must be free");
    check(grid.cell(outside_cx, outside_cy) == Cell::Unknown,
          "space behind a wall must stay unknown");

    // No holes in plain sight. Beams diverge as they travel, so without filling
    // the gaps between them the open floor ends up peppered with unknown cells --
    // and every one of those is a frontier the explorer will drive at, which is
    // what made the robot spin on the spot instead of going anywhere.
    int holes = 0;
    for (float y = -1.2f; y <= 1.2f; y += OccupancyGrid::kResolution) {
        for (float x = -2.0f; x <= 0.8f; x += OccupancyGrid::kResolution) {
            int cx = 0;
            int cy = 0;
            if (!OccupancyGrid::toCell(x, y, cx, cy)) continue;
            if (grid.cell(cx, cy) == Cell::Unknown) ++holes;
        }
    }
    std::printf("unknown cells inside open floor: %d\n", holes);
    check(holes == 0, "open floor in full view must not be left unknown");

    // Beam divergence only bites at range: at 1 degree spacing two beams are
    // 5 cm apart at 3 m and 9 cm at 5 m, so a small room hides the problem
    // entirely. This is the case that actually exercises the gap filling.
    {
        const std::vector<Segment> hall = {
            {-7.0f, -5.0f, 7.0f, -5.0f}, {7.0f, -5.0f, 7.0f, 5.0f},
            {7.0f, 5.0f, -7.0f, 5.0f},   {-7.0f, 5.0f, -7.0f, -5.0f},
        };
        Slam wide(options);
        // A couple of looks, so free space clears the evidence threshold; the
        // point being tested is the gaps between beams, not how fast a cell
        // makes up its mind.
        for (int look = 0; look < 3; ++look)
            check(wide.update(scanAt(hall, Pose2D{})), "scans of the hall must be accepted");

        int far_holes = 0;
        int far_cells = 0;
        for (float y = -4.0f; y <= 4.0f; y += OccupancyGrid::kResolution) {
            for (float x = -4.0f; x <= 4.0f; x += OccupancyGrid::kResolution) {
                const float distance = std::sqrt(x * x + y * y);
                if (distance < 3.0f || distance > 4.5f) continue;
                int cx = 0;
                int cy = 0;
                if (!OccupancyGrid::toCell(x, y, cx, cy)) continue;
                ++far_cells;
                if (wide.grid().cell(cx, cy) == Cell::Unknown) ++far_holes;
            }
        }
        std::printf("holes in a 3-4.5 m ring after one scan: %d of %d cells\n", far_holes,
                    far_cells);
        check(far_cells > 1000, "the ring should cover a decent area");
        // Without the interpolation this ring comes out about a third unknown.
        // A handful of stragglers is fine -- they are single cells, and the
        // explorer discards frontier clusters that small.
        check(far_holes * 50 < far_cells, "gaps between diverging beams must be filled in");
    }

    // A scan of nothing must not move the robot or touch the map.
    const Pose2D before = slam.pose();
    check(!slam.update(LaserScan{}), "an empty scan must be rejected");
    check(slam.matchScore() == 0.0f, "a rejected empty scan invalidates localisation quality");
    check(slam.pose().x == before.x && slam.pose().y == before.y, "a rejected scan must not move");
    {
        Slam stationary(options);
        check(stationary.update(scanAt(walls, {})), "stationary map is seeded at its origin");
        for (int i = 0; i < 10; ++i) {
            const Pose2D wobble{.02f, -.02f, .01f};
            check(stationary.update(scanAt(walls, wobble), std::nullopt, true), "small stationary scan wobble is accepted");
            check(stationary.pose().x == 0 && stationary.pose().y == 0 && stationary.pose().theta == 0,
                  "sensor wobble must not accumulate into chassis motion at rest");
        }
    }

    // Multiple beams in one revolution are correlated observations. A hit must
    // win over other rays crossing its cell, regardless of beam order.
    {
        LaserScan mixed;
        for (int i = 0; i < 60; ++i) mixed.points.push_back({1.0f, 0.0f});
        for (int i = 0; i < 60; ++i) mixed.points.push_back({2.0f, 0.0f});
        Slam first(options), reversed(options);
        check(first.update(mixed), "mixed hit/traversal scan seeds a map");
        std::reverse(mixed.points.begin(), mixed.points.end());
        check(reversed.update(mixed), "reversed beam order seeds a map");
        int x = 0, y = 0;
        OccupancyGrid::toCell(1.0f, 0.0f, x, y);
        check(first.grid().cell(x, y) == Cell::Occupied, "traversals cannot erase a same-scan hit");
        check(first.grid().raw() == reversed.grid().raw(), "mapping is independent of beam order");

        LaserScan gap;
        for (int i = 0; i < 60; ++i) gap.points.push_back({3.0f, 0.0f});
        for (int i = 0; i < 60; ++i) gap.points.push_back({0.0f, 3.0f});
        Slam blind(options);
        check(blind.update(gap), "separated groups seed a map");
        OccupancyGrid::toCell(1.0f, 1.0f, x, y);
        check(blind.grid().at(x, y) == 0, "missing angular wedge must not be painted free");
        gap.points[0].x = std::numeric_limits<float>::quiet_NaN();
        check(!blind.update(gap), "non-finite scan coordinates rejected before grid indexing");
    }

    if (failures != 0) {
        std::fprintf(stderr, "SLAM test failed: %d check(s)\n", failures);
        return 1;
    }
    std::printf("SLAM tests passed\n");
    return 0;
}
