#pragma once
#include <stdint.h>
#include <math.h>

namespace control_trace {
constexpr uint16_t ID = 21315;
constexpr uint64_t PERIOD_US = 50000;
struct Controllers {
    float angle[3] = {NAN,NAN,NAN};
    float rates[3] = {NAN,NAN,NAN};
    float output[3] = {NAN,NAN,NAN};
};

// Single latest snapshot protected by mtx_thrusters. Keep a fixed sampling
// grid through task jitter. Never queue catch-up traffic after a missed slot.
struct Slot {
    uint64_t next = 0, stamp = 0;
    float data[28]{};
    bool due(uint64_t us) const { return us >= next; }
    bool ready(uint64_t us) const { return stamp && us - stamp < PERIOD_US; }
    // The source can update on every PID tick. Only advance the wire grid
    // when a sample is actually due, even if the previous stamp was consumed.
    bool publishDue(const Slot& sample) {
        if (!due(sample.stamp)) return false;
        const uint64_t deadline = nextDeadline(sample.stamp);
        *this = sample;
        next = deadline;
        return true;
    }
    uint64_t nextDeadline(uint64_t us) const {
        return (!next || us - next >= PERIOD_US ? us : next) + PERIOD_US;
    }
    void capture(uint64_t us, const int16_t* demand, uint8_t mask, const Controllers& c,
                 float depthTarget, float depthOutput, float gx, float gy, float gz,
                 float roll, float pitch, float yaw, float depth) {
        for (unsigned i = 0; i < 8; ++i) data[i] = mask & (1u << i) ? demand[i] : 0;
        for (unsigned i = 0; i < 3; ++i) {
            data[8+i] = c.rates[i];
            data[21+i] = c.angle[i];
            data[24+i] = c.output[i];
        }
        data[11] = depthTarget;
        data[12] = mask; data[13] = 2;
        data[14] = gx; data[15] = gy; data[16] = gz;
        data[17] = roll; data[18] = pitch; data[19] = yaw; data[20] = depth;
        data[27] = depthOutput;
        stamp = us;
        if (due(us)) next = nextDeadline(us);
    }
};
extern Slot slot;
}
