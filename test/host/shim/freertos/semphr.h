#pragma once
#include <cassert>
#include "FreeRTOS.h"
struct HostMutex { bool held = false; unsigned fail_next = 0; unsigned misses = 0; };
using SemaphoreHandle_t = HostMutex*;
inline TickType_t host_max_lock_wait_ticks = 0;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new HostMutex; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t timeout) {
    if (timeout > host_max_lock_wait_ticks) host_max_lock_wait_ticks = timeout;
    if (!m) return pdFALSE;
    if (m->fail_next) { --m->fail_next; ++m->misses; return pdFALSE; }
    if (m->held) { ++m->misses; return pdFALSE; }
    m->held = true; return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t m) {
    assert(m && m->held); m->held = false; return pdTRUE;
}
