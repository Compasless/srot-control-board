// A thruster does not reverse on a small opposite demand (control/reversal_gate.h).
#include <cassert>
#include <cmath>
#include <cstdio>
#include "control/reversal_gate.h"

int main() {
    using reversal_gate::apply;
    int8_t side = 0;
    assert(apply(0.02f, side, 0.04f) == 0.02f && side == 1);      // first run sets the side
    assert(apply(-0.02f, side, 0.04f) == 0.0f && side == 1);      // small reverse: stop
    assert(apply(0.0f, side, 0.04f) == 0.0f && side == 1);        // stop keeps the side
    assert(apply(-0.02f, side, 0.04f) == 0.0f && side == 1);
    assert(apply(-0.10f, side, 0.04f) == -0.10f && side == -1);   // a real reverse passes
    assert(apply(0.03f, side, 0.04f) == 0.0f && side == -1);
    assert(apply(-0.01f, side, 0.04f) == -0.01f);                 // same side: untouched
    // Dither around zero: no reversal at all.
    side = 1; int flips = 0; int8_t last = side;
    for (int i = 0; i < 200; ++i) {
        const float out = apply((i & 1) ? 0.025f : -0.025f, side, 0.04f);
        const int8_t s = out > 0 ? 1 : (out < 0 ? -1 : 0);
        if (s && s != last) { ++flips; last = s; }
    }
    assert(flips == 0);
    // Off (0) and NaN pass through.
    side = 1; assert(apply(-0.02f, side, 0.0f) == -0.02f);
    side = 1; assert(std::isnan(apply(NAN, side, 0.04f)));
    puts("reversal_gate: ok");
    return 0;
}
