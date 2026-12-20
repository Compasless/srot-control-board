// The thruster power state when the power board's ESP-NOW frames stop (power_witness.h).
#include <cassert>
#include <cstdio>
#include "control/power_witness.h"

using namespace power_witness;

int main() {
    const uint8_t all7 = 0x7f;
    // A fresh link decides alone, whatever the ESCs say.
    assert(state(true, false, true, true, CLEAR, true, 0, all7) == CLEAR);
    assert(state(true, true, true, true, CLEAR, true, all7, all7) == CUT);
    // Underwater: link stale, armed, was clear, every ESC answering -> still clear.
    assert(state(false, false, true, true, CLEAR, true, all7, all7) == CLEAR);
    assert(state(false, false, true, true, CLEAR, true, 0xff, all7) == CLEAR);
    // Rakib cuts the pack underwater: the ESCs fall silent -> unknown, which latches.
    assert(state(false, false, true, true, CLEAR, true, 0x00, all7) == UNKNOWN);
    assert(state(false, false, true, true, CLEAR, true, 0x3f, all7) == UNKNOWN);
    // Power back on while still latched: the previous state is not clear, so it stays unknown.
    assert(state(false, false, true, true, UNKNOWN, true, all7, all7) == UNKNOWN);
    assert(state(false, false, true, true, CUT, true, all7, all7) == UNKNOWN);
    // No witness: Pico telemetry stale, nothing in use, disarmed, or the feature off.
    assert(state(false, false, true, true, CLEAR, false, all7, all7) == UNKNOWN);
    assert(state(false, false, true, true, CLEAR, true, all7, 0) == UNKNOWN);
    assert(state(false, false, false, true, CLEAR, true, all7, all7) == UNKNOWN);
    assert(state(false, false, true, false, CLEAR, true, all7, all7) == UNKNOWN);
    // Reported to the companion: a clear the ESCs vouch for is told apart from the power
    // board's own; cut and unknown are reported as they are.
    assert(reported(CLEAR, true) == CLEAR);
    assert(reported(CLEAR, false) == WITNESSED);
    assert(reported(CUT, true) == CUT);
    assert(reported(UNKNOWN, false) == UNKNOWN);
    puts("power_witness: ok");
    return 0;
}
