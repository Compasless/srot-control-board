#pragma once

#include <stdint.h>
#include "control/rotation.h"

namespace icm42605 {
struct Sample {
    rotation::Vector gyro;       // rad/s, sensor axes
    rotation::Vector accel;      // specific force in m/s², sensor axes
    uint32_t stamp_us = 0;       // data-ready edge in ESP32 boot time
};

// Call only from the navigation I2C bus owner. The last sample is retained on a miss.
bool service(Sample& sample);
uint32_t missed();
uint32_t ioErrors();
uint32_t received();
} // namespace icm42605
