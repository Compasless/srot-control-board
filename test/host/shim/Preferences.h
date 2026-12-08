#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <functional>
// In-memory NVS boundary for calibration state-machine tests, not flash timing.
class Preferences {
public:
    inline static std::map<std::string,double> data;
    inline static unsigned begins = 0, writes = 0;
    inline static bool fail_open = false, fail_write = false;
    inline static std::function<void()> on_begin;
    bool begin(const char*,bool=false) {
        ++begins;
        if (on_begin) on_begin();
        return !fail_open;
    }
    void end() {}
    size_t putFloat(const char* k,float v) {
        ++writes;
        if (fail_write) return 0;
        data[k]=v; return 4;
    }
    size_t putChar(const char* k,int8_t v) {
        ++writes;
        if (fail_write) return 0;
        data[k]=v; return 1;
    }
    size_t putUInt(const char* k,uint32_t v) {
        ++writes;
        if (fail_write) return 0;
        data[k]=v; return 4;
    }
    float getFloat(const char* k,float v=0) { return data.count(k)?data[k]:v; }
    int8_t getChar(const char* k,int8_t v=0) { return data.count(k)?data[k]:v; }
};
