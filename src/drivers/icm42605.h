#pragma once

#include <stdint.h>
#include "control/rotation.h"

namespace icm42605 {
struct Sample {
    rotation::Vector gyro;       // rad/s, sensor axes
    rotation::Vector accel;      // specific force in m/s², sensor axes
    uint32_t stamp_us = 0;       // data-ready edge in ESP32 boot time
    uint32_t max_gap_us = 0;     // longest interval between accepted edges since boot
    uint32_t late_gaps = 0;      // intervals that can exhaust controller freshness
    uint32_t gpio_edges = 0;
    uint32_t late_starts = 0;       // unused since FIFO reads: a late read loses nothing
    uint32_t admission_deferrals = 0; // I2C driver deferred before starting a transfer
    uint32_t superseded_reads = 0;  // unused since FIFO reads: a sample cannot be overtaken
    uint32_t restarts = 0;
    uint32_t stalled_ready = 0, stalled_idle = 0, stalled_io = 0;
};

// Call only from the ICM task. The last sample is retained on a miss.
bool service(Sample& sample);
// Samples already read from the FIFO, or left in it, wait: call service() again at once.
bool pending();
uint32_t missed();
uint32_t ioErrors();
uint32_t received();
} // namespace icm42605
