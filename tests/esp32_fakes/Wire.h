#pragma once
#include "Arduino.h"
#include <array>
#include <vector>
struct FakeWire {
    std::array<std::array<uint8_t,256>,128> regs{};
    std::vector<uint8_t> tx;
    std::deque<uint8_t> rx;
    uint8_t address=0, pointer=0;
    bool mpuMissing=false, shortMpu=false;
    int failWrite=-1;
    uint32_t readDelay=0;
    void begin(int,int) {}
    void setClock(int) {}
    void setTimeOut(int) {}
    void beginTransmission(uint8_t a) { address=a; tx.clear(); }
    size_t write(uint8_t b) { tx.push_back(b); return 1; }
    int endTransmission(bool=true) {
        if (address != 0x68 || mpuMissing) return 2;
        if (tx.empty()) return 0;
        pointer=tx[0];
        if (tx.size()>1) {
            if (pointer==failWrite) return 3;
            regs[address][pointer]=tx[1];
        }
        return 0;
    }
    uint8_t requestFrom(uint8_t a,uint8_t count) {
        fakeMillis+=readDelay;
        rx.clear();
        if (a==0x68 && pointer==0x3b && shortMpu) --count;
        for (int i=0;i<count;++i) rx.push_back(regs[a][pointer+i]);
        return count;
    }
    int read() { const int b=rx.front(); rx.pop_front(); return b; }
    void be(int reg,int16_t v) { regs[0x68][reg]=uint16_t(v)>>8; regs[0x68][reg+1]=v&255; }
    void defaults() {
        *this=FakeWire{};
        regs[0x68][0x75]=0x70;
        be(0x3f,8192); // +1g Z
    }
};
inline FakeWire Wire;
