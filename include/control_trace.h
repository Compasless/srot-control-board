#pragma once
#include <stdint.h>
#include <math.h>

namespace control_trace {
constexpr uint16_t ID = 21315;
// All accesses protected by mtx_thrusters. Only the stream task consumes.
struct Slot {
    bool enabled = false, requested = false;
    uint32_t renewed = 0, last = 0;
    uint64_t stamp = 0;
    float data[21]{};

    bool active(uint32_t now) const { return enabled && now - renewed < 5000; }
    bool subscribe(uint32_t now, float us) {
        if (us != 100000 && us != 0 && us != -1) return false;
        if (!active(now) || us <= 0) {
            requested = false;
            stamp = 0;
            last = now - 100;
        }
        enabled = us > 0;
        renewed = now;
        return true;
    }
    bool due(uint32_t now) const { return active(now) && now - last >= 100; }
    bool ready(uint64_t us) const { return stamp && us - stamp < 50000; }
    void sent(uint32_t now) { last = now; stamp = 0; }

    void capture(uint64_t us, const int16_t* demand, uint8_t mask,
                 float p, float q, float r, float depthTarget,
                 float gx, float gy, float gz, float roll, float pitch, float yaw, float depth) {
        for (unsigned i = 0; i < 8; ++i) data[i] = mask & (1u << i) ? demand[i] : 0;
        data[8] = p; data[9] = q; data[10] = r; data[11] = depthTarget;
        data[12] = mask; data[13] = 1;
        data[14] = gx; data[15] = gy; data[16] = gz;
        data[17] = roll; data[18] = pitch; data[19] = yaw; data[20] = depth;
        stamp = us;
        requested = false;
    }
};
extern Slot slot;
}
