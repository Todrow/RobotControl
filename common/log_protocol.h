#pragma once
// The log channel: the operator asks for the tail of the robot's black-box log.
// TCP, port 5005, one request per connection.
//
// Separate from the other channels so that reading logs cannot disturb driving
// or the map, and so that a robot built without it simply refuses the port.
//
//   control -> robot: LogRequest
//   robot -> control: uint32 byte count, then that many bytes of UTF-8 text:
//                     the last `max_lines` records whose CRC checks out, oldest
//                     first, one per line, without the " *crc" tail.
//   The robot then closes the connection.
//
// Byte order is native little-endian, same assumption protocol.h makes.

#include <cstdint>

namespace logproto {

constexpr uint16_t LOG_PORT = 5005;
// More lines than anyone reads in a dialog; bounds the reply to a few MB.
constexpr uint32_t MAX_LINES = 5000;
constexpr uint32_t MAX_REPLY_BYTES = 4u * 1024 * 1024;

#pragma pack(push, 1)
struct LogRequest {
    uint32_t max_lines;  // 1..MAX_LINES; anything else is clamped
};
#pragma pack(pop)

}  // namespace logproto
