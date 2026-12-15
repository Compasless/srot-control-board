// DEPTH_HOLD -> AUTO keeps the depth controller and its held target. The real depth
// controller holds a heavy hull (it needs +0.08 heave to stay up) at 0.20 m; then the
// mode switch is applied the old way (reset, target = depth of the moment) and the new
// way (depth_carry::keepsController), and the sink after the switch is measured.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "config.h"
#include "comms/params.h"
#include "control/depth_control.h"
#include "control/depth_carry.h"

Params g_params{};

static float sinkAfterSwitch(bool keep) {
    g_params.depth_p = 1.2f; g_params.depth_i = 0.3f; g_params.depth_d = 0.2f;
    constexpr float dt = .002f, heavy = .08f;
    float z = .20f, v = 0, tgt, held = .20f;
    depth::reset(z);
    depth::setTarget(held);
    float worst = 0;
    for (int i = 0; i < 15000; ++i) {          // 20 s hold, then 10 s after the switch
        host_millis = 1000 + i * 2;
        if (i % 25 == 0) depth::setPressureSampleStamp(millis());
        if (i == 10000) {                       // the switch, with the hull 3 cm low
            z += .03f;
            // keep: what the loop now does (keepsController is true for this switch);
            // otherwise the old reset to the depth of the moment.
            if (!keep) depth::reset(z);
            held = keep ? depth::target() : z;
            depth::setTarget(held);
        }
        const float out = depth::update(0, z, dt, tgt);   // positive = ascend
        v += (2.0f * (heavy - out) - 1.5f * v) * dt;        // down is positive
        z += v * dt;
        if (i > 10000) worst = fmaxf(worst, z - .20f);
    }
    return worst;
}

int main() {
    using M = FlightMode;
    assert(depth_carry::keepsController(M::DEPTH_HOLD, M::AUTO, true, true, false));
    assert(!depth_carry::keepsController(M::DEPTH_HOLD, M::AUTO, false, true, false));
    assert(!depth_carry::keepsController(M::DEPTH_HOLD, M::AUTO, true, false, false));
    assert(depth_carry::keepsController(M::AUTO, M::DEPTH_HOLD, true, true, true));
    assert(!depth_carry::keepsController(M::AUTO, M::DEPTH_HOLD, true, true, false));
    assert(!depth_carry::keepsController(M::STABILIZE, M::AUTO, true, true, true));
    assert(!depth_carry::keepsController(M::DEPTH_HOLD, M::SURFACE, true, true, true));
    const float reset = sinkAfterSwitch(false), kept = sinkAfterSwitch(true);
    std::printf("deepest below 0.20 m after the switch: reset %.3f m, kept %.3f m\n", reset, kept);
    assert(reset > .05f);      // the old path: target moves down 3 cm and the hull sinks more
    assert(kept < .035f);      // kept: back toward 0.20 from the 3 cm offset, no further sink
    std::puts("depth_carry ok");
}
