#include "logger.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <stdexcept>

#ifdef _WIN32
#include <io.h>
#include <share.h>
#include <sys/stat.h>
#else
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace {

#ifdef _WIN32
int openAppend(const fs::path& path) {
    int fd = -1;
    _wsopen_s(&fd, path.c_str(), _O_WRONLY | _O_CREAT | _O_APPEND | _O_BINARY, _SH_DENYNO,
              _S_IREAD | _S_IWRITE);
    return fd;
}
long long writeSome(int fd, const char* data, std::size_t size) {
    return _write(fd, data, static_cast<unsigned>(std::min<std::size_t>(size, 1u << 30)));
}
int syncFd(int fd) { return _commit(fd); }
void closeFd(int fd) { _close(fd); }
// NTFS has no directory fsync; the create is journalled on its own.
void syncDirectory(const fs::path&) {}
#else
int openAppend(const fs::path& path) {
    return ::open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
}
long long writeSome(int fd, const char* data, std::size_t size) { return ::write(fd, data, size); }
int syncFd(int fd) { return ::fdatasync(fd); }
void closeFd(int fd) { ::close(fd); }
// A file whose directory entry never reached the disk is gone after power
// loss, however carefully its contents were synced.
void syncDirectory(const fs::path& directory) {
    const int fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return;
    ::fsync(fd);
    ::close(fd);
}
#endif

// Segment files are exactly six digits + ".log"; anything else in the
// directory is not ours to number or delete.
bool segmentIndex(const fs::path& path, std::uint64_t& index) {
    if (path.extension() != ".log") return false;
    const std::string stem = path.stem().string();
    if (stem.size() != 6 || !std::all_of(stem.begin(), stem.end(), [](char c) { return c >= '0' && c <= '9'; }))
        return false;
    index = std::stoull(stem);
    return true;
}

std::string segmentName(std::uint64_t index) {
    char name[32];
    std::snprintf(name, sizeof(name), "%06llu.log", static_cast<unsigned long long>(index));
    return name;
}

std::string formatTime(std::chrono::system_clock::time_point now) {
    const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &seconds);
#else
    localtime_r(&seconds, &tm);
#endif
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
    char text[40];
    const std::size_t length = std::strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &tm);
    std::snprintf(text + length, sizeof(text) - length, ".%03d", static_cast<int>(ms));
    return text;
}

const char* levelName(Logger::Level level) {
    switch (level) {
        case Logger::Level::Info: return "INFO";
        case Logger::Level::Debug: return "DEBUG";
        case Logger::Level::Error: return "ERROR";
    }
    return "UNKNOWN";
}

void appendEscaped(std::string& out, std::string_view text) {
    for (const char c : text) {
        if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out += c;
    }
}

const std::array<std::uint32_t, 256>& crcTable() {
    static const std::array<std::uint32_t, 256> table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[i] = c;
        }
        return t;
    }();
    return table;
}

}  // namespace

std::uint32_t Logger::crc32(std::string_view data) noexcept {
    const auto& table = crcTable();
    std::uint32_t crc = 0xFFFFFFFFu;
    for (const char c : data) crc = table[(crc ^ static_cast<unsigned char>(c)) & 0xFF] ^ (crc >> 8);
    return crc ^ 0xFFFFFFFFu;
}

std::string Logger::sealRecord(std::string_view body) {
    char tail[16];
    std::snprintf(tail, sizeof(tail), " *%08x\n", static_cast<unsigned>(crc32(body)));
    std::string line;
    line.reserve(body.size() + 11);
    line.append(body);
    line.append(tail);
    return line;
}

bool Logger::verifyRecord(std::string_view line) noexcept {
    if (line.size() < 10 || line[line.size() - 10] != ' ' || line[line.size() - 9] != '*') return false;
    std::uint32_t stored = 0;
    for (const char c : line.substr(line.size() - 8)) {
        stored <<= 4;
        if (c >= '0' && c <= '9') stored |= static_cast<std::uint32_t>(c - '0');
        else if (c >= 'a' && c <= 'f') stored |= static_cast<std::uint32_t>(c - 'a' + 10);
        else return false;
    }
    return stored == crc32(line.substr(0, line.size() - 10));
}

Logger::Logger(const fs::path& directory, LoggerOptions options)
    : m_directory(directory), m_options(options) {
    if (m_options.max_segment_bytes == 0) m_options.max_segment_bytes = 1;
    if (m_options.sync_interval_ms < 0) m_options.sync_interval_ms = 0;
    std::error_code ec;
    fs::create_directories(m_directory, ec);
    if (ec) throw std::runtime_error("Cannot create log directory " + m_directory.string() + ": " + ec.message());
    for (const auto& entry : fs::directory_iterator(m_directory, ec)) {
        std::uint64_t index = 0;
        if (entry.is_regular_file() && segmentIndex(entry.path(), index))
            m_segment_index = std::max(m_segment_index, index);
    }
    openNextSegment();
    if (m_fd < 0) throw std::runtime_error("Cannot open log segment in " + m_directory.string());
    m_last_sync = std::chrono::steady_clock::now();
    m_thread = std::thread(&Logger::writerLoop, this);
}

Logger::~Logger() {
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_running = false;
    }
    m_cv.notify_one();
    if (m_thread.joinable()) m_thread.join();
    closeSegment();
}

void Logger::enqueue(Level level, const std::string& message) {
    const std::string time = formatTime(std::chrono::system_clock::now());
    const bool urgent = level == Level::Error || m_options.sync_interval_ms == 0;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        std::string body = std::to_string(m_next_seq++);
        body += ' ';
        body += time;
        body += " [";
        body += levelName(level);
        body += "] ";
        appendEscaped(body, message);
        m_pending += sealRecord(body);
        m_pending_urgent = m_pending_urgent || urgent;
    }
    // Ordinary records wake the writer too: writing them promptly costs only a
    // syscall, and the sync that follows is still paced by the interval.
    m_cv.notify_one();
}

void Logger::writerLoop() {
    const auto interval = std::chrono::milliseconds(m_options.sync_interval_ms);
    std::unique_lock<std::mutex> lock(m_mutex);
    for (;;) {
        const auto ready = [this] { return !m_pending.empty() || !m_running; };
        if (!ready()) {
            if (m_dirty) m_cv.wait_until(lock, m_last_sync + interval, ready);
            else m_cv.wait(lock, ready);
        }
        std::string batch;
        batch.swap(m_pending);
        const bool urgent = m_pending_urgent;
        m_pending_urgent = false;
        const bool stopping = !m_running;
        lock.unlock();

        if (!batch.empty()) writeBatch(batch);
        if (m_dirty && (urgent || stopping || std::chrono::steady_clock::now() - m_last_sync >= interval))
            syncFile();

        lock.lock();
        if (stopping && m_pending.empty()) break;
    }
}

void Logger::writeBatch(const std::string& data) {
    if (m_fd >= 0 && m_segment_bytes > 0 && m_segment_bytes + data.size() > m_options.max_segment_bytes)
        openNextSegment();
    // A segment that failed to open (stick pulled, disk full) is retried on
    // every batch; what arrives in between is lost, and said so on stderr.
    if (m_fd < 0) openNextSegment();
    if (m_fd < 0) return;

    std::size_t written = 0;
    while (written < data.size()) {
        const long long n = writeSome(m_fd, data.data() + written, data.size() - written);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) {
            std::fprintf(stderr, "[log] write to %s failed: %s\n", m_directory.string().c_str(), std::strerror(errno));
            closeSegment();
            return;
        }
        written += static_cast<std::size_t>(n);
    }
    m_segment_bytes += written;
    m_dirty = true;
}

void Logger::syncFile() {
    if (m_fd >= 0 && syncFd(m_fd) != 0)
        std::fprintf(stderr, "[log] sync failed: %s\n", std::strerror(errno));
    m_dirty = false;
    m_last_sync = std::chrono::steady_clock::now();
}

void Logger::closeSegment() {
    if (m_fd < 0) return;
    if (m_dirty) syncFile();
    closeFd(m_fd);
    m_fd = -1;
}

void Logger::openNextSegment() {
    closeSegment();
    const fs::path path = m_directory / segmentName(++m_segment_index);
    m_fd = openAppend(path);
    if (m_fd < 0) {
        std::fprintf(stderr, "[log] cannot open %s: %s\n", path.string().c_str(), std::strerror(errno));
        return;
    }
    m_segment_bytes = 0;
    syncDirectory(m_directory);
    pruneOldSegments();
}

void Logger::pruneOldSegments() {
    if (m_options.max_total_bytes == 0) return;
    std::vector<std::pair<std::uint64_t, fs::path>> segments;
    std::uint64_t total = 0;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(m_directory, ec)) {
        std::uint64_t index = 0;
        if (!entry.is_regular_file(ec) || !segmentIndex(entry.path(), index)) continue;
        total += entry.file_size(ec);
        segments.emplace_back(index, entry.path());
    }
    std::sort(segments.begin(), segments.end());
    for (const auto& [index, path] : segments) {
        if (total <= m_options.max_total_bytes || index == m_segment_index) break;
        const std::uint64_t size = fs::file_size(path, ec);
        if (fs::remove(path, ec)) total -= std::min(total, size);
    }
}
