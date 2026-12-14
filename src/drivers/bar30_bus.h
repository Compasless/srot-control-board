#pragma once
#include <stdint.h>

namespace bar30 {
struct ClearResult {
    uint8_t before = 0, after = 0, clocks = 0; // bit 1 SDA, bit 0 SCL
    bool stop = false;
};

// Pins are open drain. A high write releases a line. Do not clock a held
// SCL or claim STOP unless both lines actually rise. One shared stretch
// budget keeps even a shorted clock bounded (<= 215 us of explicit waits).
template<class Pins>
void pulseBus(Pins& io, ClearResult& r) {
    r.before = io.lines();
    io.sda(true);
    io.scl(true);
    unsigned stretch = 20;
    auto clockHigh = [&]() {
        io.half();
        while (!(io.lines() & 1)) {
            if (!stretch) return false;
            --stretch;
            io.half();
        }
        return true;
    };
    bool ok = clockHigh();
    while (ok && r.clocks < 9) {
        io.scl(false);
        io.half();
        const bool low = !(io.lines() & 1);
        io.scl(true);
        ok = low && clockHigh();
        if (ok) ++r.clocks;
    }
    if (ok) {
        io.scl(false);
        io.sda(false);
        io.half();
        const bool low = io.lines() == 0;
        io.scl(true);
        ok = low && clockHigh() && !(io.lines() & 2);
        io.sda(true);
        io.half();
    }
    r.after = io.lines();
    r.stop = ok && r.after == 3;
}

// Single producer (command task), single consumer (SensorRead).
bool queueCheck(uint32_t now);
bool takeCheck(uint32_t& stamp);
bool tryClear(ClearResult& r); // false = shared port busy, no pins changed
void reportRecovery(const char* text, bool warning);
} // namespace bar30
