#pragma once

#include <stdint.h>
#include "control/rotation.h"
#include "control/inertial_attitude.h"

namespace icm_control_sample {

// A single coherent estimate from the ICM worker. The original gyro time
// determines its lifetime, including when the control task skips a cycle.
struct Sample {
    rotation::Quaternion attitude;
    rotation::Vector angles, rates, linear;
    rotation::Vector pulled;         // rad, inertial_attitude.h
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

// The arm state as the control task last read it under mtx_control, for the tasks
// that outrank it on its core. The ICM worker preempts the control task, so a
// zero-wait try of that lock failed whenever the control task held it: thousands
// of times an hour on 2026-12-15 (ICM_ARM_LK), each one an unknown arm state that
// paused, and after two in 20 ms restarted, the gyro-bias seed.
void publishArmed(bool armed, uint32_t nowUs);
// Armed or Disarmed if published within maxAgeUs of nowUs, otherwise Unknown.
inertial::ArmState armed(uint32_t nowUs, uint32_t maxAgeUs);
// Five control ticks: a control task that has not read the lock for this long
// is itself in trouble, and the arm state is unknown.
constexpr uint32_t armedMaxAgeUs = 10000;

// Whether the outputs the control task last published were all stopped or neutral,
// with no motor test: the gravity holdover's "propulsion quiet". Published by the
// control task beside the outputs, for the same reason as the arm state: a try of
// mtx_thrusters missed whenever the worker preempted the holder, and one miss restarts
// the holdover's 500 ms quiet period, so armed it almost never engaged.
void publishQuiet(bool quiet, uint32_t nowMs);
// True only if published quiet within maxAgeMs of nowMs.
bool quiet(uint32_t nowMs, uint32_t maxAgeMs);

} // namespace icm_control_sample
