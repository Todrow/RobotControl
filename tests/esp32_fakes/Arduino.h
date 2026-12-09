#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <deque>
#include <string>
#include <algorithm>
inline uint32_t fakeMillis = 0;
inline uint32_t millis() { return fakeMillis; }
inline void delay(uint32_t ms) { fakeMillis += ms; }
constexpr int SERIAL_8N1 = 0, INPUT = 0, ADC_11db = 0;
inline void pinMode(int,int) {}
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(int,int) {}
inline int analogRead(int) { return 1024; }
inline int analogReadMilliVolts(int) { return 1234; }
inline uint32_t fakeDuty[2] = {};
inline bool ledcAttachChannel(int,int,int,int) { return true; }
inline void ledcWriteChannel(int ch,uint32_t duty) { fakeDuty[ch] = duty; }
struct FakeSerial {
    std::deque<char> input;
    std::string output;
    void begin(int,int=0,int=0,int=0) {}
    int available() { return static_cast<int>(input.size()); }
    int read() { if (input.empty()) return -1; const char c=input.front(); input.pop_front(); return c; }
    int availableForWrite() { return 1024; }
    size_t write(const uint8_t* p,size_t n) { output.append(reinterpret_cast<const char*>(p),n); return n; }
    void println(const char* s) { output += s; output += '\n'; }
    template<class... A> void printf(const char* fmt,A... a) {
        char buffer[256]; std::snprintf(buffer,sizeof(buffer),fmt,a...); output += buffer;
    }
    void feed(const char* s) { while (*s) input.push_back(*s++); }
};
inline FakeSerial Serial, Serial1;
