#ifdef SROT_ICM_CONTROL
#include "control/icm_control_sample.h"
#include <freertos/FreeRTOS.h>
#include <atomic>

namespace icm_control_sample {

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Sample s_latest;
static RateSample s_history[historySize];
static unsigned s_next = 0, s_count = 0;

// The ICM worker and control task hand off bounded in-memory copies without
// touching the general sensor mutex.
void publish(const Sample& sample) {
    portENTER_CRITICAL(&s_mux);
    const bool restarted = sample.generation != s_latest.generation;
    if (!sample.stamp_us || restarted) s_count = 0;
    if (sample.stamp_us && (restarted || sample.stamp_us != s_latest.stamp_us)) {
        s_history[s_next].rates = sample.rates;
        s_history[s_next].stamp_us = sample.stamp_us;
        s_next = (s_next + 1) % historySize;
        if (s_count < historySize) ++s_count;
    }
    s_latest = sample;
    portEXIT_CRITICAL(&s_mux);
}

Input take() {
    Input input;
    portENTER_CRITICAL(&s_mux);
    input.sample = s_latest;
    input.count = s_count;
    const unsigned oldest = s_next + historySize - s_count;
    for (unsigned i = 0; i < s_count; ++i) {
        input.history[i] = s_history[(oldest + i) % historySize];
    }
    s_count = 0;
    portEXIT_CRITICAL(&s_mux);
    return input;
}

// One word, so the stamp and the arm bit can never be read from two writes:
// the stamp's lowest bit carries the arm state, and 0 means never published.
static std::atomic<uint32_t> s_armed{0};

void publishArmed(bool armed, uint32_t nowUs) {
    uint32_t word = (nowUs & ~1u) | (armed ? 1u : 0u);
    if (!word) word = 2;
    s_armed.store(word, std::memory_order_release);
}

inertial::ArmState armed(uint32_t nowUs, uint32_t maxAgeUs) {
    const uint32_t word = s_armed.load(std::memory_order_acquire);
    if (!word) return inertial::ArmState::Unknown;
    // Published after nowUs was read: it is fresh.
    const int32_t age = static_cast<int32_t>(nowUs - (word & ~1u));
    if (age > static_cast<int32_t>(maxAgeUs)) return inertial::ArmState::Unknown;
    return (word & 1u) ? inertial::ArmState::Armed : inertial::ArmState::Disarmed;
}

static std::atomic<uint32_t> s_quiet{0};

void publishQuiet(bool quiet, uint32_t nowMs) {
    uint32_t word = (nowMs & ~1u) | (quiet ? 1u : 0u);
    if (!word) word = 2;
    s_quiet.store(word, std::memory_order_release);
}

bool quiet(uint32_t nowMs, uint32_t maxAgeMs) {
    const uint32_t word = s_quiet.load(std::memory_order_acquire);
    if (!(word & 1u)) return false;
    const int32_t age = static_cast<int32_t>(nowMs - (word & ~1u));
    return age < static_cast<int32_t>(maxAgeMs);
}

} // namespace icm_control_sample
#endif
