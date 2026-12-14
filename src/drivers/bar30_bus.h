#pragma once
#include <stdint.h>

namespace bar30 {
struct ClearResult {
    uint8_t before = 0, after = 0, clocks = 0; // bit 1 SDA, bit 0 SCL
    bool stop = false;
    bool idle() const { return before == 3 && after == 3; }
    bool ready() const { return idle() || stop; }
};

// Pins are open drain. A high write releases a line. Do not clock a held
// SCL or claim STOP unless both lines actually rise. One shared stretch
// budget keeps even a shorted clock bounded (<= 215 us of explicit waits).
template<class Pins>
void pulseBus(Pins& io, ClearResult& r) {
    // Under the port lock, sample the real pads BEFORE changing their routing.
    // A NACK with both lines released needs only a device retry. Leave a
    // held SCL alone too. Only SDA low with SCL high warrants clock recovery.
    r = {};
    r.before = r.after = io.lines();
    if (r.before != 1) return;
    io.takeOver();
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
    if (!io.restore()) r.stop = false;
}

// Single producer (command task), single consumer (SensorRead).
bool queueCheck(uint32_t now);
bool takeCheck(uint32_t& stamp);
bool tryClear(ClearResult& r); // false = shared port busy, no pins changed
void reportRecovery(const char* text, bool warning);
} // namespace bar30
