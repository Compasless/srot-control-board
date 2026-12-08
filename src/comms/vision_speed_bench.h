#pragma once

#include <cmath>
#include <cstdint>

namespace vision_speed_bench {

// Owned by Task_MAVLink. Capture stamps are on the board's boot clock.
struct Receiver {
    static constexpr uint64_t maxAgeUs = 400000;
    static constexpr float maxSpeedMps = 3.0f;

    uint64_t capture_us = 0;
    uint32_t receive_age_us = 0;
    int32_t accepted = 0;
    int32_t rejected = 0;
    float x = 0.0f;
    float y = 0.0f;
    float variance_x = 0.0f, variance_y = 0.0f;

    bool fresh(uint64_t now_us) const {
        return capture_us != 0 && now_us >= capture_us && now_us - capture_us < maxAgeUs;
    }

    bool observe(bool permitted, uint64_t now_us, uint64_t stamp_us,
                 float vx, float vy, float var_x, float var_y) {
        if (!permitted || stamp_us <= capture_us || stamp_us > now_us ||
            now_us - stamp_us >= maxAgeUs ||
            !std::isfinite(vx) || !std::isfinite(vy) ||
            std::fabs(vx) > maxSpeedMps || std::fabs(vy) > maxSpeedMps ||
            !std::isfinite(var_x) || !std::isfinite(var_y) || var_x <= 0 || var_y <= 0) {
            if (rejected < INT32_MAX) ++rejected;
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

}  // namespace vision_speed_bench
