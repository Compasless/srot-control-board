// SURFACE against the depth controller, with the gains flown on 2026-12-15.
//
// In water (2026-12-14) SURFACE stepped the target to 0: the vertical pair saturated,
// pitch authority went with it, the hull rose 3 to 4.5 cm/s nose up to 31 degrees, and
// once floating it kept pushing up at full power until the pack was flat. Disarmed, the
// same hull rose ~10 cm/s on its own. Bars: the heave demand never saturates on the way
// up, the hull still rises at least as fast as SURFACE_ASCENT_M_S allows, and once it is
// floating (shallower than FS_SURFACE_DEPTH_M) no thrust pushes it up.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "config.h"
#include "comms/params.h"
#include "control/depth_control.h"

Params g_params{};

int main() {
    g_params.depth_p = 1.2f; g_params.depth_i = 0.3f; g_params.depth_d = 0.2f;
    g_params.depth_flte = 2; g_params.depth_slew = 2;
    constexpr float dt = .002f;
    // A hull 50 g heavy (the worse case for surfacing), heave authority 0.5 m/s^2 per unit,
    // water drag that caps it near 0.5 m/s at full output.
    constexpr float heavy = -0.05f, authority = 0.5f, drag = 1.0f;
    float z = 2.0f, w = 0;                  // depth (down) and its rate
    depth::reset(z);
    float peak = 0, surfacedAt = -1;
    for (int i = 0; i < 30000; ++i) {
        host_millis = 1000 + i * 2;
        if (i % 25 == 0) depth::setPressureSampleStamp(host_millis);
        const float out = depth::surface(z, dt);
        if (z > FS_SURFACE_DEPTH_M + 0.05f) peak = fmaxf(peak, fabsf(out));
        if (z < FS_SURFACE_DEPTH_M) {
            assert(out <= 0.0f);           // floating: never push up
            if (surfacedAt < 0) surfacedAt = i * dt;
        }
        const float up = authority * out + heavy - drag * (-w);   // w is down-rate
        w -= up * dt;
        z += w * dt;
        if (z < 0) { z = 0; w = 0; }
        assert(depth::target() >= 0.0f);
    }
    std::printf("SURFACE from 2 m: peak heave %.3f, at the float band after %.1f s\n",
                peak, surfacedAt);
    assert(peak < 0.9f);                                     // never saturated on the way up
    assert(surfacedAt > 0 && surfacedAt < (2.0f - FS_SURFACE_DEPTH_M) / SURFACE_ASCENT_M_S + 6.0f);

    // A hull below the band rising on its own buoyancy is not pushed down out of it.
    depth::reset(0.4f);
    float out = 0;
    for (int i = 0; i < 2000; ++i) { host_millis += 2; out = depth::surface(0.4f, dt); }
    assert(out > 0.0f);                                      // below the band it ascends
    // Entered from STABILIZE with a stale target at the surface: no step to it.
    depth::setTarget(0.0f);
    host_millis += 10000;
    out = depth::surface(1.5f, dt);
    assert(depth::target() > 1.4f && out < 0.3f);
    // A buoyant hull rising faster than the ramp is not pushed back down.
    depth::reset(1.0f);
    for (int i = 0; i < 50; ++i) { host_millis += 2; out = depth::surface(1.0f - 0.004f * i, dt); }
    assert(out >= -0.02f);
    std::printf("depth_surface: PASS\n");
    return 0;
}
