#ifdef SROT_ICM_CONTROL
#include "control/icm_control_sample.h"
#include <freertos/FreeRTOS.h>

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

} // namespace icm_control_sample
#endif
