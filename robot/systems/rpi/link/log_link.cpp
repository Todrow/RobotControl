#include "systems/rpi/link/socket_utils.h"

#include "systems/rpi/link/log_link.h"

#include <algorithm>
#include <cstdio>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include "log_protocol.h"
#include "systems/rpi/logging/logger.h"

namespace fs = std::filesystem;

namespace {

// Segment files as the logger names them: six digits + ".log".
bool isSegment(const fs::path& path) {
    const std::string stem = path.stem().string();
    return path.extension() == ".log" && stem.size() == 6 &&
           std::all_of(stem.begin(), stem.end(), [](char c) { return c >= '0' && c <= '9'; });
}

// The last `max_lines` valid records, oldest first. Walks the segments newest
// first and stops as soon as it has enough, so a full stick costs one or two
// files, not a gigabyte. The segment being written is read like any other: its
// unfinished last line fails the CRC and is skipped.
std::string tail(const fs::path& directory, uint32_t max_lines) {
    std::vector<fs::path> segments;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(directory, ec))
        if (entry.is_regular_file(ec) && isSegment(entry.path())) segments.push_back(entry.path());
    std::sort(segments.begin(), segments.end());

    std::deque<std::string> lines;
    for (auto it = segments.rbegin(); it != segments.rend() && lines.size() < max_lines; ++it) {
        std::ifstream in(*it, std::ios::binary);
        std::vector<std::string> valid;
        for (std::string line; std::getline(in, line);)
            if (Logger::verifyRecord(line)) valid.push_back(line.substr(0, line.size() - 10));
        for (auto v = valid.rbegin(); v != valid.rend() && lines.size() < max_lines; ++v)
            lines.push_front(std::move(*v));
    }

    std::string text;
    for (const auto& line : lines) {
        if (text.size() + line.size() + 1 > logproto::MAX_REPLY_BYTES) break;
        text += line;
        text += '\n';
    }
    return text;
}

void serve(net::Socket& client, const fs::path& directory, const std::atomic<bool>& running) {
    logproto::LogRequest request{};
    if (net::recvExact(client.get(), &request, sizeof(request),
                       net::Clock::now() + std::chrono::seconds(2), running) != net::IoResult::Ok)
        return;
    const uint32_t max_lines = std::clamp<uint32_t>(request.max_lines, 1, logproto::MAX_LINES);

    const std::string text = tail(directory, max_lines);
    const uint32_t size = static_cast<uint32_t>(text.size());
    const auto deadline = net::Clock::now() + std::chrono::seconds(5);
    if (net::sendExact(client.get(), &size, sizeof(size), deadline, running) != net::IoResult::Ok) return;
    net::sendExact(client.get(), text.data(), text.size(), deadline, running);
}

}  // namespace

void runLogLink(const fs::path& log_directory, RobotState& state) {
    net::Socket server = net::listenOn(logproto::LOG_PORT);
    if (!server) {
        std::fprintf(stderr, "[log] cannot listen on %u (socket error %d); log viewer disabled\n",
                     static_cast<unsigned>(logproto::LOG_PORT), net::lastError());
        return;
    }
    std::printf("[log] log channel on %u\n", static_cast<unsigned>(logproto::LOG_PORT));

    while (state.running.load()) {
        net::Socket client;
        std::string peer;
        const auto accepted =
            net::acceptClient(server.get(), client, peer,
                              net::Clock::now() + std::chrono::milliseconds(200), state.running);
        if (accepted == net::IoResult::Timeout) continue;
        if (accepted != net::IoResult::Ok) break;
        serve(client, log_directory, state.running);
    }
}
