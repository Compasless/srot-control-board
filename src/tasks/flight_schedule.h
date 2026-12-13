#pragma once
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace flight_schedule {

// xTaskDelayUntil reports whether the kernel actually blocked the task.
// A tick can pass between sampling the finish time and entering FreeRTOS.
// Never repay missed releases with an immediate second actuator pass.
struct Release { bool late, skipped; };
inline Release wait(uint32_t& last, uint32_t period) {
    const bool late = xTaskGetTickCount() - last > period;
    if (xTaskDelayUntil(&last, period) != pdFALSE) return {late, false};
    vTaskDelay(1);
    last = xTaskGetTickCount();
    return {late, true};
}

} // namespace flight_schedule
