// The battery and leak read cadence in the sensor task (issue #51, second half).
//
// The production block is extracted from tasks/task_sensor_read.cpp at build time (the runner
// writes analog_cadence_block.inc). A sensor pass can take hundreds of milliseconds when the
// bus is starved, so the cadence must count clock time, not passes: at 50 passes a slow task
// read the battery and leak once every several seconds.
#include <cstdint>
#include <cstdio>
#include "Arduino.h"

namespace analog_mon {
struct Sample {};
static int reads = 0;
static void read(Sample&, float, float, bool) { ++reads; }
}  // namespace analog_mon

struct {
    float pm1_vmult = 1.0f;
    float leak_en = 1.0f;
} g_params;
#define BATT_CURR_MULT 1.0f

// Declarations as the task has them, before the loop.
static const uint8_t ANLG_DIV = 500 / 10;   // the old pass count, 50
static uint8_t anlg_cnt = 0;
static const uint32_t ANLG_PERIOD_MS = 100;
static uint32_t anlg_ms = 0;
static analog_mon::Sample an;

// One pass of the sensor task: the block under test, then the pass takes cost_ms.
static void pass(uint32_t cost_ms) {
#include "analog_cadence_block.inc"
    host_millis += cost_ms;
}

int main() {
    // Slow passes: 300 ms each, 6 s of sensor task. A battery and leak read every 100 ms of
    // clock time is one per pass; the old 50-pass count gives none in the first 15 s.
    host_millis = 1000;
    for (int i = 0; i < 20; ++i) pass(300);
    const int slow = analog_mon::reads;
    if (slow < 15) {
        std::printf("analog_cadence: slow passes gave %d battery/leak reads in 20 passes (need 15)\n", slow);
        std::printf("analog_cadence: FAIL\n");
        return 1;
    }

    // Fast passes: 2 ms each, 2 s. Ten reads a second, as before the change.
    analog_mon::reads = 0;
    for (int i = 0; i < 1000; ++i) pass(2);
    const int fast = analog_mon::reads;
    if (fast < 18 || fast > 22) {
        std::printf("analog_cadence: fast passes gave %d reads in 2 s (need 18 to 22)\n", fast);
        std::printf("analog_cadence: FAIL\n");
        return 1;
    }
    std::printf("analog_cadence: PASS (slow passes %d reads in 20 passes; fast passes %d reads in 2 s)\n",
                slow, fast);
    return 0;
}
