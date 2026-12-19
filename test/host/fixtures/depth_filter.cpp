// DEPTH_FLTE and DEPTH_SLEW against the real depth controller: a single 4 cm pressure
// step (the pool fault of 2026-12-15) and a genuine depth change, filter off and on.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "config.h"
#include "comms/params.h"
#include "control/depth_control.h"

Params g_params{};

struct Run { float kick, settle, final_out, maxStep; };

// 500 Hz loop, 20 Hz pressure held between samples, target 1.0 m. A one-sample glitch
// at 1 s; a real 0.1 m deeper offset from 2 s on.
static Run run(float flte, float slew) {
    g_params.depth_p = 1.2f; g_params.depth_i = 0.3f; g_params.depth_d = 0.0f;
    g_params.depth_flte = flte; g_params.depth_slew = slew;
    constexpr float dt = .002f;
    depth::reset(1.0f);
    float tgt, held = 1.0f, prev = 0, base = 0;
    Run r{0, 0, 0, 0};
    for (int i = 0; i < 2500; ++i) {
        host_millis = 1000 + i * 2;
        if (i % 25 == 0) {
            const int k = i / 25;
            held = (i >= 1000 ? 1.1f : 1.0f) + (k == 20 ? 0.04f : 0.0f);
        }
        const float out = depth::update(0, held, dt, tgt);
        if (i > 0) r.maxStep = fmaxf(r.maxStep, fabsf(out - prev));
        if (i == 499) base = out;
        if (i >= 500 && i < 1000) r.kick = fmaxf(r.kick, fabsf(out - base));
        if (i == 1250) r.settle = out;
        prev = out;
    }
    r.final_out = prev;
    return r;
}

int main() {
    const Run off = run(0, 0), filt = run(2, 0), slewOnly = run(0, 2), both = run(2, 2);
    for (auto [n, r] : {std::pair{"off", off}, {"FLTE 2", filt}, {"SLEW 2", slewOnly}, {"FLTE 2 + SLEW 2", both}})
        std::printf("%-16s glitch kick %.4f  step-to-step max %.4f  0.5 s after real change %.3f  end %.3f\n",
                    n, r.kick, r.maxStep, r.settle, r.final_out);
    // Off reproduces the raw controller: P turns the 4 cm sample into a 0.048 kick.
    assert(off.kick > 0.045f);
    // A 2 Hz filter passes 1-exp(-0.05/0.08) = 46 % of a one-sample (50 ms) glitch, and
    // turns its instant 0.12 jump into a ramp: the jump is what the hull feels as a jerk.
    assert(filt.kick < 0.55f * off.kick);
    assert(filt.maxStep < 0.1f * off.maxStep);
    // ...and still answers a real depth change in the same direction, within 0.5 s.
    assert(filt.settle > 0.5f * off.settle && filt.settle > 0.08f);
    // The slew bound holds on every tick: 2/s at 500 Hz is 0.004 per tick.
    assert(slewOnly.maxStep <= 2.0f * .002f + 1e-6f);
    assert(both.maxStep <= 2.0f * .002f + 1e-6f);
    assert(off.maxStep > 0.04f);
    // Both reach the same steady output: neither changes where the loop settles.
    assert(fabsf(both.final_out - off.final_out) < 0.01f);
    assert(fabsf(slewOnly.final_out - off.final_out) < 0.01f);
    // Defaults are what flew on 2026-12-15.
    assert(DEF_DEPTH_FLTE == 2.0f && DEF_DEPTH_SLEW == 0.3f);   // as flown 2026-12-18
    std::puts("depth_filter ok");
}
