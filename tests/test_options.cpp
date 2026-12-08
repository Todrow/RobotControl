#include "options.h"
#include <cmath>
#include <cstdio>
#include <vector>

bool parse(std::initializer_list<const char*> args, RobotOptions& options) {
    std::vector<char*> argv;
    for (auto a : args) argv.push_back(const_cast<char*>(a));
    return parseOptions(static_cast<int>(argv.size()), argv.data(), options);
}
int main() {
    RobotOptions defaults;
    if (!parse({"robot"}, defaults)) return 1;
    if (defaults.lidar.zone.red_base_mm < 100) return 2;
    RobotOptions sized;
    if (!parse({"robot", "--robot-radius", "23", "--lidar-device", "COM5",
                "--lidar-front-offset", "90"}, sized)) return 3;
    if (sized.lidar.zone.red_base_mm < 100 || sized.lidar.device != "COM5") return 4;
    if (sized.autonomy.clearanceM() <= thresholdsFor(sized.lidar.zone,
        sized.autonomy.speed * sized.lidar.zone.max_speed_mm_s).red_mm / 1000.0f) return 5;
    RobotOptions unsafe;
    if (parse({"robot", "--obstacle-red-max", "200"}, unsafe)) return 6;
    RobotOptions blind;
    if (parse({"robot", "--drive-uart", "--lidar-source", "sim"}, blind)) return 7;
    std::puts("Option validation passed");
    return 0;
}
