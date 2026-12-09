#pragma once
#include <cstring>
#include <vector>
struct Preferences {
    inline static std::vector<unsigned char> saved;
    bool begin(const char*,bool) { return true; }
    void end() {}
    size_t getBytesLength(const char*) { return saved.size(); }
    size_t getBytes(const char*,void* p,size_t n) {
        if (saved.size()!=n) return 0;
        std::memcpy(p,saved.data(),n); return n;
    }
    size_t putBytes(const char*,const void* p,size_t n) {
        const auto* bytes=static_cast<const unsigned char*>(p);
        saved.assign(bytes,bytes+n); return n;
    }
};
