#pragma once
#include <map>
#include <string>
// In-memory NVS boundary for calibration state-machine tests, not flash timing.
class Preferences {
public:
    inline static std::map<std::string,double> data;
    bool begin(const char*,bool=false) { return true; }
    void end() {}
    size_t putFloat(const char* k,float v) { data[k]=v; return 4; }
    size_t putChar(const char* k,int8_t v) { data[k]=v; return 1; }
    float getFloat(const char* k,float v=0) { return data.count(k)?data[k]:v; }
    int8_t getChar(const char* k,int8_t v=0) { return data.count(k)?data[k]:v; }
};
