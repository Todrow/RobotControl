// Standalone black-box logger test: a temp directory, no robot.
//   c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Irobot
//       tests/test_logger.cpp robot/systems/rpi/logging/logger.cpp -o /tmp/t -pthread && /tmp/t
//
// Checks what the logger promises about power loss: every record is one line
// with a CRC that the reader accepts, a torn last line is rejected without
// taking its neighbours along, segments rotate at the size limit and carry on
// numbering after a restart, and the oldest segments go when the cap is hit.
#include "systems/rpi/logging/logger.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace {

int failures = 0;

void check(bool condition, const std::string& what) {
    if (condition) return;
    std::fprintf(stderr, "FAIL: %s\n", what.c_str());
    ++failures;
}

std::vector<fs::path> segmentsIn(const fs::path& dir) {
    std::vector<fs::path> files;
    for (const auto& entry : fs::directory_iterator(dir)) files.push_back(entry.path());
    std::sort(files.begin(), files.end());
    return files;
}

std::vector<std::string> linesOf(const fs::path& file) {
    std::ifstream in(file, std::ios::binary);
    std::vector<std::string> lines;
    for (std::string line; std::getline(in, line);) lines.push_back(line);
    return lines;
}

fs::path freshDir(const char* name) {
    const fs::path dir = fs::temp_directory_path() / name;
    fs::remove_all(dir);
    return dir;
}

void recordFormat() {
    // Standard CRC-32, the one zlib and read_blackbox.py compute.
    check(Logger::crc32("123456789") == 0xCBF43926u, "crc32 check value");
    const std::string sealed = Logger::sealRecord("0 hello");
    check(sealed.back() == '\n', "sealed record ends the line");
    const std::string line = sealed.substr(0, sealed.size() - 1);
    check(Logger::verifyRecord(line), "sealed record verifies");
    check(!Logger::verifyRecord(line.substr(0, line.size() - 3)), "torn record is rejected");
    std::string flipped = line;
    flipped[2] = 'j';
    check(!Logger::verifyRecord(flipped), "corrupted body is rejected");
}

void writesVerifiableLines() {
    const fs::path dir = freshDir("robot_logger_test_lines");
    {
        Logger log(dir);
        log.info("speed=", 42, " ok");
        log.error("multi\nline\\message");
        log.debug("last");
    }
    const auto files = segmentsIn(dir);
    check(files.size() == 1 && files[0].filename() == "000001.log", "first segment is 000001.log");
    const auto lines = linesOf(files[0]);
    check(lines.size() == 3, "one line per record, embedded newline escaped");
    for (const auto& line : lines) check(Logger::verifyRecord(line), "record verifies: " + line);
    check(lines.size() == 3 && lines[1].find("[ERROR] multi\\nline\\\\message") != std::string::npos,
          "newline and backslash are escaped");
    check(lines.size() == 3 && lines[0].rfind("0 ", 0) == 0 && lines[2].rfind("2 ", 0) == 0,
          "records carry sequence numbers");

    // A power cut halfway through a record: the earlier ones must survive.
    {
        std::ofstream out(files[0], std::ios::binary | std::ios::app);
        out << "3 2026-01-01 00:00:00.000 [INFO] cut sh";
    }
    int valid = 0;
    for (const auto& line : linesOf(files[0])) valid += Logger::verifyRecord(line);
    check(valid == 3, "torn tail costs only itself");
    fs::remove_all(dir);
}

void rotatesAndResumesNumbering() {
    const fs::path dir = freshDir("robot_logger_test_rotate");
    LoggerOptions options;
    options.max_segment_bytes = 1024;
    options.max_total_bytes = 0;
    {
        Logger log(dir, options);
        for (int i = 0; i < 200; ++i) {
            log.info("record ", i, " padding padding padding");
            // Give the writer separate batches, so rotation is exercised
            // between writes and not just once per giant batch.
            if (i % 10 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    const auto first_run = segmentsIn(dir);
    check(first_run.size() > 3, "log rotated into several segments");
    std::size_t records = 0;
    for (const auto& file : first_run) {
        for (const auto& line : linesOf(file)) {
            records += Logger::verifyRecord(line);
        }
    }
    check(records == 200, "no record lost across rotation");

    { Logger log(dir, options); log.info("second run"); }
    const auto second_run = segmentsIn(dir);
    check(second_run.size() == first_run.size() + 1, "restart opens a new segment");
    check(second_run.back().filename().string() > first_run.back().filename().string(),
          "restart continues the numbering");
    fs::remove_all(dir);
}

void prunesOldest() {
    const fs::path dir = freshDir("robot_logger_test_prune");
    LoggerOptions options;
    options.max_segment_bytes = 1024;
    options.max_total_bytes = 4096;
    {
        Logger log(dir, options);
        for (int i = 0; i < 400; ++i) {
            log.info("record ", i, " padding padding padding");
            if (i % 10 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    std::uintmax_t total = 0;
    const auto files = segmentsIn(dir);
    for (const auto& file : files) total += fs::file_size(file);
    // The cap is checked when a segment opens, so the one being written may
    // overshoot it by up to a segment.
    check(total <= options.max_total_bytes + options.max_segment_bytes + 512, "total size held near the cap");
    check(!files.empty() && files.front().filename() != "000001.log", "oldest segment was deleted");
    fs::remove_all(dir);
}

}  // namespace

int main() {
    recordFormat();
    writesVerifiableLines();
    rotatesAndResumesNumbering();
    prunesOldest();
    if (failures) {
        std::fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("logger: all checks passed\n");
    return 0;
}
