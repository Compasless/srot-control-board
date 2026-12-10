#pragma once

#include <stdint.h>
#include "control/rotation.h"

namespace icm_control_sample {

// A single coherent estimate from the ICM worker. The original gyro time
// determines its lifetime, including when the control task skips a cycle.
struct Sample {
    rotation::Quaternion attitude;
    rotation::Vector angles, rates, linear;
    uint32_t stamp_us = 0, stamp_ms = 0;
    uint32_t generation = 0;
    bool holdover = false;
    bool ever_valid = false;
};

constexpr unsigned historySize = 4;

struct RateSample {
    rotation::Vector rates;
    uint32_t stamp_us = 0;
};

struct Input {
    Sample sample;
    RateSample history[historySize];
    unsigned count = 0;
};

void publish(const Sample& sample);
Input take();

} // namespace icm_control_sample
