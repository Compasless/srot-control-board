// =============================================================================
//  control/power_witness — what the thruster power state is when the power board goes quiet
// =============================================================================
#pragma once
#include <stdint.h>

namespace power_witness {

// Kill states as the control loop counts them.
constexpr int CLEAR = 0, CUT = 1, UNKNOWN = 2;
// As reported to the companion (KILL_ST): a CLEAR the ESCs vouch for, the power board out
// of reach, is told apart from one the power board itself sent, so an operator underwater
// sees why the outputs are live rather than a kill state nobody reports.
constexpr int WITNESSED = 3;

// The power board reports the Hall switch over ESP-NOW, and 2.4 GHz does not cross water:
// at 0.15 m on 2026-12-18 its frames stopped, the state went UNKNOWN after 2 s and the
// outputs were inhibited in the middle of a dive. The ESCs run off the same switched pack,
// so their DShot telemetry is a second witness the water cannot block: a cut silences
// every ESC, and the Pico drops its PRESENT bit 500 ms later.
//
// So a stale link, while armed, after a fresh CLEAR, with the Pico link fresh and every
// output in use answering, reads CLEAR. Anything less stays UNKNOWN and latches the
// inhibit as before. A fresh CUT always wins, and arming still needs a fresh link.
__attribute__((noinline)) inline int state(bool link_fresh, bool link_kill, bool armed, bool enabled, int previous,
                 bool pico_fresh, uint8_t esc_present, uint8_t in_use) {
    if (link_fresh) return link_kill ? CUT : CLEAR;
    if (!enabled || !armed || previous != CLEAR || !pico_fresh || in_use == 0) return UNKNOWN;
    return (esc_present & in_use) == in_use ? CLEAR : UNKNOWN;
}

inline int reported(int state, bool link_fresh) {
    return state == CLEAR && !link_fresh ? WITNESSED : state;
}

}  // namespace power_witness
