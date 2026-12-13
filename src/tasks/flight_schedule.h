#pragma once
#include <stdint.h>

namespace flight_schedule {

// vTaskDelayUntil adds period even when it cannot sleep. A deadline exactly
// due is useful work. Once late, discard past releases and aim at now+1,
// without spinning through old actuator frames. Unsigned math spans tick wrap.
inline bool resync(uint32_t& last, uint32_t period, uint32_t now) {
    const uint32_t elapsed = now - last;
    if (elapsed > period) last = now + 1u - period;
    return elapsed >= period;
}

} // namespace flight_schedule
