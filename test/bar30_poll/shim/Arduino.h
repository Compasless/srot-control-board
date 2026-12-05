#pragma once
// Host-only boundary for the Bar30 driver. The clock is simulated and advances only when
// the test (or a delay()) moves it, so a blocking wait inside poll() is visible.
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cassert>
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
using std::isfinite;
inline uint32_t host_millis = 0;
inline uint32_t host_delay_calls = 0;
inline uint32_t millis() { return host_millis; }
inline uint32_t micros() { return host_millis * 1000u; }
inline void delay(uint32_t ms) { ++host_delay_calls; host_millis += ms; }
inline void yield() {}
