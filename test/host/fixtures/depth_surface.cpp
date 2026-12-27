// SURFACE against the depth controller, with the gains flown on 2026-12-15.
//
// In water (2026-12-14) SURFACE stepped the target to 0: the vertical pair saturated,
// pitch authority went with it, the hull rose 3 to 4.5 cm/s nose up to 31 degrees, and
// once floating it kept pushing up at full power until the pack was flat. Disarmed, the
// same hull rose ~10 cm/s on its own. Bars: the heave demand never saturates on the way
// up, and the hull rises at least as fast as SURFACE_ASCENT_M_S allows. At the top a hull
// that floats gets no thrust, and one that is heavy (the pool hull of 2026-12-18 hung on
// 5 % throttle) is held there: cutting its lift at FS_SURFACE_DEPTH_M left it pulsing at
// 0.25 m and then sinking (found in the simulator, 2026-12-24).
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "config.h"
#include "comms/params.h"
#include "control/depth_control.h"

Params g_params{};

constexpr float dt = .002f;
static float bar_noise() {                  // about 1 cm, as the installed sensor reads
    static uint32_t x = 1;
    x = x * 1664525u + 1013904223u;
    return (float(x >> 16) / 65536.0f - .5f) * .03f;
}

// Up for 60 s from 2 m. `weight` is its push at rest, m/s^2, positive when it floats; it loses
// buoyancy as its top leaves the water, 6 cm down.
// `zero`: how deep the sensor was when it was zeroed; `authority`: the vertical pair at full, m/s^2 (3: the pool hull's).
static float s_shallowest;
static void ascend(const char* name, float weight, float& deepest_late, float& push_late, float zero = 0, float authority = 0.5f) {
    constexpr float drag = 1.0f, top = .06f;
    float z = 2.0f, w = 0, peak = 0, surfacedAt = -1;
    deepest_late = 0; push_late = 0; s_shallowest = z;
    host_millis += 60000;
    depth::reset(z);
    for (int i = 0; i < 30000; ++i) {
        host_millis += 2;
        static float seen = 2.0f;
        if (i % 25 == 0) { depth::setPressureSampleStamp(host_millis); seen = z - zero + bar_noise(); }
        const float out = depth::surface(seen, dt);
        if (z > FS_SURFACE_DEPTH_M + 0.05f) peak = fmaxf(peak, fabsf(out));
        if (z < FS_SURFACE_DEPTH_M && surfacedAt < 0) surfacedAt = i * dt;
        if (i > 15000) {                    // the last half minute
            deepest_late = fmaxf(deepest_late, z);
            push_late += out / 15000;
            if (out < 0.0f) std::abort();   // never back down
        }
        const float up = authority * out + weight - (z < top ? 40.0f * (top - z) : 0.0f) + drag * w;
        w -= up * dt;
        z += w * dt;
        s_shallowest = fminf(s_shallowest, z);
        assert(depth::target() >= -SURFACE_PAST_M);
    }
    std::fprintf(stderr, "SURFACE from 2 m, %s: peak heave %.3f, at the float band after %.1f s, then no deeper than %.2f m on %.3f of thrust\n",
                name, peak, surfacedAt, deepest_late, push_late);
    assert(peak < 0.9f);                                     // never saturated on the way up
    assert(surfacedAt > 0 && surfacedAt < (2.0f - FS_SURFACE_DEPTH_M) /
           (g_params.depth_vel_max > 0 ? g_params.depth_vel_max : SURFACE_ASCENT_M_S) + 6.0f);
}

int main() {
    g_params.depth_p = 1.2f; g_params.depth_i = 0.3f; g_params.depth_d = 0.2f;
    g_params.depth_flte = 2; g_params.depth_slew = 2;
    float deepest, push;
    g_params.depth_pos_p = DEF_DEPTH_POS_P; g_params.depth_vel_p = DEF_DEPTH_VEL_P;
    g_params.depth_vel_i = DEF_DEPTH_VEL_I; g_params.depth_trim = DEF_DEPTH_TRIM;
    for (float cascade : {0.0f, DEF_DEPTH_VEL_MAX}) {        // the single loop and the cascade
        g_params.depth_vel_max = cascade;
        ascend("50 g heavy", -0.05f, deepest, push);
        assert(deepest < 0.14f);                             // up there, and it stays
        ascend("floating", 0.05f, deepest, push);
        assert(deepest < 0.14f && push < 0.01f);             // and this one's motors rest
        // Zeroed in somebody's hands 10 cm under: what the sensor calls the surface is not. The hull's top, 6 cm above the sensor here, still has to show.
        ascend("50 g heavy, zeroed 10 cm deep", -0.05f, deepest, push, 0.10f, 3.0f);
        std::fprintf(stderr, "    its top came %.1f cm out\n", 6 - 100 * s_shallowest);
        assert(s_shallowest < 0.03f);
    }
    g_params.depth_vel_max = 0;

    // A hull below the band rising on its own buoyancy is not pushed down out of it.
    host_millis += 60000;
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
    // The sensor's own depths from a final (simulated arena 165, 2026-12-27): held 13 cm under, SURFACE asked for, and up 2 cm in the first two seconds,
    // its target still on the way to the top. That was taken for the surface: the hull was held 6 cm under it and hung there for a minute.
    static const float seen[] = {.13f, .13f, .13f, .125f, .115f, .115f};      // every half second
    host_millis += 60000;
    depth::reset(.13f);
    for (int i = 0; i < 1250; ++i) {
        host_millis += 2;
        const float at = i * dt * 2; const int k = int(at);
        if (i % 25 == 0) depth::setPressureSampleStamp(host_millis);
        depth::surface(k < 5 ? seen[k] + (at - k) * (seen[k + 1] - seen[k]) : seen[5], dt);
    }
    std::fprintf(stderr, "after 2.5 s it aims at %.3f m\n", depth::target());
    assert(depth::target() < -0.1f);
    // Pushed all the way and still no higher for a second and a half: that is the surface for this hull, and it is held there.
    for (int i = 0; i < 1500; ++i) { host_millis += 2; if (i % 25 == 0) depth::setPressureSampleStamp(host_millis); depth::surface(.115f, dt); }
    assert(depth::target() > .1f);
    std::printf("depth_surface: PASS\n");
    return 0;
}
