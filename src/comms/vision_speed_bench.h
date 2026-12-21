#pragma once

#include <cmath>
#include <cstdint>

namespace vision_speed_bench {

// Why a sample was refused, first matching cause in this order (#226).
enum Reject : uint8_t {
    REJECT_SOURCE = 0,     // not the companion's camera component
    REJECT_NOT_NEWER,      // duplicate or time-reversed capture stamp
    REJECT_FUTURE,         // stamped after it arrived
    REJECT_EXPIRED,        // older than maxAgeUs when it arrived
    REJECT_INVALID,        // non-finite or implausible velocity, or a bad variance
    REJECT_COUNT
};

// Owned by Task_MAVLink. Capture stamps are on the board's boot clock.
struct Receiver {
    static constexpr uint64_t maxAgeUs = 400000;
    static constexpr float maxSpeedMps = 3.0f;

    uint64_t capture_us = 0;
    uint32_t receive_age_us = 0;
    int32_t accepted = 0;
    int32_t rejected = 0;
    int32_t rejected_by[REJECT_COUNT] = {};
    float x = 0.0f;
    float y = 0.0f;
    float variance_x = 0.0f, variance_y = 0.0f;

    bool fresh(uint64_t now_us) const {
        return capture_us != 0 && now_us >= capture_us && now_us - capture_us < maxAgeUs;
    }

    bool observe(bool permitted, uint64_t now_us, uint64_t stamp_us,
                 float vx, float vy, float var_x, float var_y) {
        const int cause =
            !permitted ? REJECT_SOURCE :
            stamp_us <= capture_us ? REJECT_NOT_NEWER :
            stamp_us > now_us ? REJECT_FUTURE :
            now_us - stamp_us >= maxAgeUs ? REJECT_EXPIRED :
            (!std::isfinite(vx) || !std::isfinite(vy) ||
             std::fabs(vx) > maxSpeedMps || std::fabs(vy) > maxSpeedMps ||
             !std::isfinite(var_x) || !std::isfinite(var_y) || var_x <= 0 || var_y <= 0)
                ? REJECT_INVALID : -1;
        if (cause >= 0) {
            if (rejected < INT32_MAX) ++rejected;
            if (rejected_by[cause] < INT32_MAX) ++rejected_by[cause];
            return false;
        }
        capture_us = stamp_us;
        receive_age_us = static_cast<uint32_t>(now_us - stamp_us);
        x = vx;
        y = vy;
        variance_x = var_x;
        variance_y = var_y;
        if (accepted < INT32_MAX) ++accepted;
        return true;
    }
};

// VEL_REC, the receiver's record for the companion (DEBUG_FLOAT_ARRAY, 1 Hz):
//   0 format (1)   1 accepted   2 delivered to control   3 replaced before control
//   4..8 rejected by cause (REJECT_* order)   9 receive age of the last accepted, ms
//   10, 11 its capture stamp, high and low 24 bits of the board microseconds
// Counts are since boot; a float holds them exactly below 2^24 (25 days at 7.5 Hz).
static constexpr float RECORD_FORMAT = 1.0f;
static constexpr int RECORD_FIELDS = 12;

inline void packRecord(const Receiver& r, int32_t delivered, int32_t replaced, float* out) {
    out[0] = RECORD_FORMAT;
    out[1] = float(r.accepted);
    out[2] = float(delivered);
    out[3] = float(replaced);
    for (int i = 0; i < REJECT_COUNT; ++i) out[4 + i] = float(r.rejected_by[i]);
    out[9] = r.accepted ? r.receive_age_us / 1000.0f : NAN;
    out[10] = float(uint32_t(r.capture_us >> 24) & 0xFFFFFFu);
    out[11] = float(uint32_t(r.capture_us) & 0xFFFFFFu);
}

}  // namespace vision_speed_bench
