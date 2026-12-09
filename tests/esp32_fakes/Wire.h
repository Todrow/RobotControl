#pragma once
#include "Arduino.h"
#include <array>
#include <vector>
struct FakeWire {
    std::array<std::array<uint8_t,256>,128> regs{};
    std::vector<uint8_t> tx;
    std::deque<uint8_t> rx;
    uint8_t address=0, pointer=0;
<<<<<<< HEAD
    bool mpuMissing=false, shortMpu=false;
=======
    bool mpuMissing=false, magMissing=false, shortMpu=false;
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
    int failWrite=-1;
    uint32_t readDelay=0;
    void begin(int,int) {}
    void setClock(int) {}
    void setTimeOut(int) {}
    void beginTransmission(uint8_t a) { address=a; tx.clear(); }
    size_t write(uint8_t b) { tx.push_back(b); return 1; }
    int endTransmission(bool=true) {
<<<<<<< HEAD
        if (address != 0x68 || mpuMissing) return 2;
        if (tx.empty()) return 0;
        pointer=tx[0];
        if (tx.size()>1) {
            if (pointer==failWrite) return 3;
=======
        if (address!=0x68 && address!=0x2c) return 2;
        if (address==0x68 && mpuMissing) return 2;
        if (address==0x2c && (magMissing || (regs[0x68][0x6a]&0x20) || !(regs[0x68][0x37]&2))) return 2;
        if (tx.empty()) return 0;
        pointer=tx[0];
        if (tx.size()>1) {
            if (address==0x68 && pointer==failWrite) return 3;
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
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
<<<<<<< HEAD
    void defaults() {
        *this=FakeWire{};
        regs[0x68][0x75]=0x70;
        be(0x3f,8192); // +1g Z
=======
    void le(int reg,int16_t v) { regs[0x2c][reg]=v&255; regs[0x2c][reg+1]=uint16_t(v)>>8; }
    void defaults() {
        *this=FakeWire{};
        regs[0x68][0x75]=0x70;
        regs[0x68][0x6a]=0x20; // bypass initially disabled
        be(0x3f,8192); // +1g Z
        regs[0x2c][0]=0x80;
        regs[0x2c][9]=1;
        le(1,1125); le(3,0); le(5,1312);
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
    }
};
inline FakeWire Wire;
