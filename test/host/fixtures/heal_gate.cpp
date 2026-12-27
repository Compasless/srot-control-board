// The BNO085 self-heal rate limit (issue #51).
//
// The production block is extracted from drivers/bno085.cpp at build time (the runner writes
// heal_gate_block.inc). enableReportsChecked() takes 300 ms here, as a blocking I2C re-enable
// does on the bus. The rate limit must count the 200 ms from when the attempt ENDED: when it
// counts from the start, a slow attempt re-triggers on the very next pass, and the sensor
// task spends its time re-enabling reports instead of reading them.
#include <cstdint>
#include <cstdio>
#include <vector>
#include "Arduino.h"

struct Sample {};

static uint32_t s_attitude_current = 0;   // zero: progress is measured from the session start
static uint32_t s_last_attitude_ms = 0;
static uint32_t s_session_start_ms = 0;
static uint32_t s_recovery_until = 0;
static uint32_t s_last_heal_ms = 0;

static std::vector<std::pair<uint32_t, uint32_t>> g_attempts;   // (start, end) of each re-enable
static bool enableReportsChecked() {
    const uint32_t start = millis();
    host_millis += 300;                    // the blocking I2C work
    g_attempts.push_back({start, millis()});
    return true;
}
static bool restart(Sample&) { return true; }

// One pass of the self-heal block. Returns false when the block restarts the session.
static bool heal(Sample& out) {
#include "heal_gate_block.inc"
    return true;
}

int main() {
    // Starved from the start of the session: every pass wants a heal.
    Sample out;
    host_millis = 1000;
    s_session_start_ms = 1000;
    s_recovery_until = 0;
    s_last_heal_ms = 0;
    s_attitude_current = 0;
    const uint32_t end_at = 3000;
    while (host_millis < end_at) {
        heal(out);
        host_millis += 1;                  // one pass of the sensor task
    }

    int failures = 0;
    if (g_attempts.size() < 2) {
        std::printf("  too few re-enables to judge: %zu\n", g_attempts.size());
        ++failures;
    }
    for (size_t i = 1; i < g_attempts.size(); ++i) {
        const uint32_t gap = g_attempts[i].first - g_attempts[i - 1].second;   // end to next start
        if (gap <= 200) {
            std::printf("  re-enable %zu started %u ms after the previous one ended (need > 200)\n",
                        i, (unsigned)gap);
            ++failures;
        }
    }
    if (failures) { std::printf("heal_gate: FAIL\n"); return 1; }
    std::printf("heal_gate: PASS (%zu re-enables, each held off 200 ms after it ended)\n",
                g_attempts.size());
    return 0;
}
