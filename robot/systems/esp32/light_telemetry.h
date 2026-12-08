#pragma once
#include <cstdio>

inline bool parseLightTelemetry(const char* line, int& raw, int& millivolts) noexcept {
    unsigned r = 0, mv = 0;
    int end = 0;
    if (std::sscanf(line, "LIGHT:%u|MV:%u%n", &r, &mv, &end) != 2 || end <= 0 ||
        r > 4095 || mv > 3600 || (line[end] != '\0' && !(line[end] == '\r' && line[end+1] == '\0')))
        return false;
    raw = static_cast<int>(r); millivolts = static_cast<int>(mv); return true;
}
