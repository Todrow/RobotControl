#include "systems/rpi/lidar/scan_processing.h"
#include <cstdio>
#include <limits>

struct Point { float angle; uint16_t distance; uint8_t intensity; };
int main() {
    int failures = 0;
    const auto check = [&](bool ok, const char* msg) {
        if (!ok) { std::fprintf(stderr, "%s\n", msg); ++failures; }
    };
    std::vector<Point> points;
    for (int d = 0; d < 360; ++d) points.push_back({static_cast<float>(d), 3000, 100});
    auto result = lidar_processing::convert(points, 1500.0f, 0.0f, false);
    check(result.scan.size() == 360, "all valid beams retained for mapping");
    for (int s = 0; s < 6; ++s)
        check(distanceAt(result.distances, s) == 1500.0f, "far echoes prove near field clear");
    check(result.scan.points[90].y < -2.9f, "clockwise 90 degrees is robot right");
    points[359].distance = 150;
    check(lidar_processing::convert(points, 1500.0f, 0.0f, false).distances.forward < 86,
          "front wraparound obstacle retained");
    points.erase(points.begin() + 30, points.begin() + 90);
    check(std::isnan(lidar_processing::convert(points, 1500.0f, 0.0f, false).distances.forward_right),
          "missing sector is unknown, never clear");
    for (auto& p : points) p.intensity = 0;
    result = lidar_processing::convert(points, 1500.0f, 0.0f, false);
    check(result.scan.empty() && std::isnan(result.distances.forward), "zero confidence rejected");
    points = {{std::numeric_limits<float>::quiet_NaN(), 300, 100}, {0, 0, 100}, {0, 13000, 100}};
    check(lidar_processing::convert(points, 1500.0f, 0.0f, false).scan.empty(), "invalid beams rejected");
    points = {{90, 1000, 100}};
    check(lidar_processing::convert(points, 1500.0f, 90.0f, false).scan.points[0].x > .99f,
          "mounting offset rotates sensor front");
    check(lidar_processing::convert(points, 1500.0f, 0.0f, true).scan.points[0].y > .99f,
          "mirrored mounting reverses angular direction");
    return failures ? 1 : 0;
}
