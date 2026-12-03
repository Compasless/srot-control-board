#pragma once
#include <cassert>
#include "FreeRTOS.h"
// `sliced`: the holder runs on the same core at the same priority and is always mid-hold
// when the taker runs (the phase lock measured on the board). A zero-wait take misses; a
// take that waits lets the holder finish its microsecond hold, so it succeeds, and the
// holder is mid-hold again by the next take.
struct HostMutex { bool held = false; bool sliced = false; bool lent = false;
                   unsigned fail_next = 0; unsigned misses = 0; };
using SemaphoreHandle_t = HostMutex*;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new HostMutex; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t wait) {
    if (!m) return pdFALSE;
    if (m->fail_next) { --m->fail_next; ++m->misses; return pdFALSE; }
    if (m->held && m->sliced && wait > 0) { m->lent = true; return pdTRUE; }
    if (m->held) { ++m->misses; return pdFALSE; }
    m->held = true; return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t m) {
    assert(m && m->held);
    if (m->lent) { m->lent = false; return pdTRUE; }   // the sliced holder resumes its hold
    m->held = false; return pdTRUE;
}
