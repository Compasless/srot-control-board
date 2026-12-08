// The mixer's scale-down reaches the integrators (#99).
//
// The real mixer, the real rate and depth controllers, in the order the flight
// loop runs them: controllers, then mix, then the delivered fraction goes back
// for the next tick. Gains here are synthetic; they exercise the rule, not a hull.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "comms/params.h"
#include "control/attitude_control.h"
#include "control/depth_control.h"
#include "control/mixer.h"
#include "control/pid.h"

Params g_params{};

static const float DT = 0.002f;   // 500 Hz

static void gains() {
    g_params = Params{};
    g_params.rat_yaw_p = 0.18f; g_params.rat_yaw_i = 1.0f; g_params.rat_yaw_imax = 0.5f;
    g_params.rat_rll_p = 0.135f; g_params.rat_rll_i = 1.0f; g_params.rat_rll_imax = 0.5f;
    g_params.rat_pit_p = 0.135f; g_params.rat_pit_i = 1.0f; g_params.rat_pit_imax = 0.5f;
    g_params.depth_p = 0.5f; g_params.depth_i = 1.0f;
    attitude::reset(); depth::reset(1.0f);
}

// The flight loop's mix, as task_control_loop.cpp writes it (extracted by the
// harness): mix, then the delivered fraction back to both controllers.
static mixer::Authority flightMix(float roll, float pitch, float yaw,
                                  float thr, float fwd, float lat) {
    float norm[NUM_THRUSTERS];
#include "flight_mix.inc"
    for (int m = 0; m < NUM_THRUSTERS; ++m) assert(fabsf(norm[m]) <= 1.0f + 1e-6f);
    return delivered;
}

// One tick: a persistent yaw-rate error under a surge demand. `feed_back` false is
// the loop as it was, which told the controllers nothing.
static mixer::Authority tick(float yaw_rate_error, float forward, bool feed_back) {
    const float yaw = attitude::rateAxis(2, yaw_rate_error, 0.0f, DT);
    if (feed_back) return flightMix(0, 0, yaw, 0, forward, 0);
    float out[NUM_THRUSTERS];
    mixer::Authority delivered;
    mixer::mix(0, 0, yaw, 0, forward, 0, out, &delivered);
    return delivered;
}

int main() {
    // 1. The number is the scale-down itself: forward 1.0 with yaw 0.5 drives one
    //    horizontal thruster to 1.5, so two thirds of that group is delivered.
    {
        gains();
        float out[NUM_THRUSTERS];
        mixer::Authority a;
        mixer::mix(0, 0, 0.5f, 0, 1.0f, 0, out, &a);
        assert(fabsf(a.yaw - 1.0f / 1.5f) < 1e-6f);
        assert(a.roll == 1.0f && a.pitch == 1.0f && a.heave == 1.0f);   // the other group is whole
        mixer::mix(0.5f, 0, 0, 1.0f, 0, 0, out, &a);
        assert(fabsf(a.heave - 1.0f / 1.5f) < 1e-6f && a.roll == a.heave && a.pitch == a.heave);
        assert(a.yaw == 1.0f);
        mixer::mix(0, 0, 0.2f, 0, 0.5f, 0, out, &a);                   // inside the limits
        assert(a.yaw == 1.0f && a.heave == 1.0f);
        // Without the argument mix() is the function it was.
        float plain[NUM_THRUSTERS];
        mixer::mix(0, 0, 0.5f, 0, 1.0f, 0, out, &a);
        mixer::mix(0, 0, 0.5f, 0, 1.0f, 0, plain);
        for (int m = 0; m < NUM_THRUSTERS; ++m) assert(out[m] == plain[m]);
    }

    // 2. The defect. Full surge, a yaw-rate error the cut axis cannot remove, 5 s.
    //    Told nothing, the integrator climbs to its clamp against the cut.
    gains();
    for (int i = 0; i < 2500; ++i) tick(0.2f, 1.0f, false);
    const float unaware = attitude::rateIntegral(2);
    assert(unaware > 0.49f);

    // 3. The fix. Same five seconds with the delivered fraction fed back: the
    //    integrator holds from the first tick the axis is cut.
    gains();
    mixer::Authority last;
    for (int i = 0; i < 2500; ++i) last = tick(0.2f, 1.0f, true);
    const float aware = attitude::rateIntegral(2);
    assert(last.yaw < PID::AUTHORITY_CUT);
    assert(aware < 0.002f);                       // one tick of lag, no more
    assert(aware < unaware / 100.0f);

    // 4. It may still unwind while cut: an error of the other sign pulls it back.
    gains();
    for (int i = 0; i < 500; ++i) tick(0.2f, 0.0f, true);     // not cut: charges normally
    const float charged = attitude::rateIntegral(2);
    assert(charged > 0.19f && charged < 0.21f);               // 0.2 rad/s for 1 s
    for (int i = 0; i < 250; ++i) tick(-0.05f, 1.0f, true);   // cut, error reversed
    const float after = attitude::rateIntegral(2);
    assert(after < charged - 0.02f);

    // 5. Not cut means not touched: with surge inside the limits the integrator is
    //    the one it always was, to the bit.
    gains();
    for (int i = 0; i < 1000; ++i) tick(0.1f, 0.3f, true);
    const float fed = attitude::rateIntegral(2);
    gains();
    for (int i = 0; i < 1000; ++i) tick(0.1f, 0.3f, false);
    assert(fed == attitude::rateIntegral(2));

    // 6. Depth: a roll demand that saturates the vertical group cuts heave, and the
    //    depth integrator holds; released, it integrates again.
    gains();
    float tgt;
    for (int i = 0; i < 1000; ++i) {
        const float thr = depth::update(0, 1.3f, DT, tgt);    // 0.3 m too deep
        const mixer::Authority a = flightMix(1.0f, 0, 0, thr, 0, 0);
        assert(a.heave < PID::AUTHORITY_CUT);
    }
    const float held = fabsf(depth::integral());
    assert(held < 0.002f);
    for (int i = 0; i < 500; ++i) {
        depth::update(0, 1.3f, DT, tgt);
        depth::setAuthority(1.0f);
    }
    assert(fabsf(depth::integral()) > 0.25f);                 // 0.3 m for 1 s

    // 7. A reset forgets the cut, and nonsense is treated as whole.
    PID p; p.setGains(0, 1, 0); p.setLimits(1, 1);
    p.setAuthority(0.5f); p.reset();
    p.update(1, 0, 0.01f); p.update(1, 0, 0.01f);
    assert(p.integral() > 0.019f);
    p.reset(); p.setAuthority(NAN);
    p.update(1, 0, 0.01f); p.update(1, 0, 0.01f);
    assert(p.integral() > 0.019f);

    // 8. The telemetry takes the worst since it last asked, then starts again.
    float h, v;
    mixer::takeWorstAuthority(h, v);
    assert(h < PID::AUTHORITY_CUT && v < PID::AUTHORITY_CUT);   // the loop above reported its cuts
    mixer::Authority w; w.yaw = 0.7f; w.pitch = 0.4f;
    mixer::noteFlightAuthority(w);
    mixer::noteFlightAuthority(mixer::Authority{});
    mixer::takeWorstAuthority(h, v);
    assert(h == 0.7f && v == 0.4f);
    mixer::takeWorstAuthority(h, v);
    assert(h == 1.0f && v == 1.0f);

    printf("authority: unaware integrator %.3f, told %.5f; unwinds while cut; untouched inside limits\n",
           unaware, aware);
    return 0;
}
