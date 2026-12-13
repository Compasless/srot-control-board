#pragma once

// Keep the hottest control paths out of the ESP32 shared flash interface.
// Optimize those functions for speed without fast-math. They still call
// flash code and cannot run with cache disabled or in interrupt context.
#if defined(__XTENSA__) && defined(SROT_ICM_CONTROL)
#include <esp_attr.h>
#define SROT_FLIGHT_IRAM IRAM_ATTR __attribute__((optimize("O2")))
#define SROT_FLIGHT_SHARED __attribute__((noinline))
#else
#define SROT_FLIGHT_IRAM
#define SROT_FLIGHT_SHARED inline
#endif
