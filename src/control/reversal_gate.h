// =============================================================================
//  control/reversal_gate — a thruster does not reverse on a small opposite demand
// =============================================================================
#pragma once
#include <math.h>
#include <stdint.h>

namespace reversal_gate {

// Any demand past 0.005 is lifted to MOT_SPIN_MIN in its own direction, so a demand
// dithering around zero became alternating +3 % / -3 % kicks, each one a reversal
// through the ESC: 3-4 reversals a second on four outputs while holding 0.20 m on
// 2026-12-18, seen from the deck as jerky roll and pitch. Here a demand opposite to the
// direction the thruster last ran stops it instead, until it passes `hyst`.
// `side`: +1 / -1 the direction it last ran, 0 = not run since arming.
__attribute__((noinline)) inline float apply(float n, int8_t& side, float hyst) {
    if (!(hyst > 0.0f) || !isfinite(n)) return n;
    const int8_t want = n > 0.0f ? 1 : (n < 0.0f ? -1 : 0);
    if (want == 0) return 0.0f;            // a stop keeps the side: it is not a reversal
    if (side == 0 || want == side) { side = want; return n; }
    if (fabsf(n) < hyst) return 0.0f;      // small and opposite: stop, do not reverse
    side = want;
    return n;
}

}  // namespace reversal_gate
