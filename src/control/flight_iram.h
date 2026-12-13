#pragma once

// Keep the hottest control paths out of the ESP32 shared flash interface.
// This changes instruction placement only. These tasks still call flash code
// and must never run with the cache disabled or in interrupt context.
#if defined(__XTENSA__) && defined(SROT_ICM_CONTROL)
#include <esp_attr.h>
#define SROT_FLIGHT_IRAM IRAM_ATTR
#else
#define SROT_FLIGHT_IRAM
#endif
