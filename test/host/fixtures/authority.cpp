// The mixer's scale-down reaches the integrators (#99).
//
// The real mixer, the real rate and depth controllers, in the order the flight
// loop runs them: controllers, then mix, then the delivered fraction goes back
// for the next tick. Gains here are synthetic; they exercise the rule, not a hull.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "control/attitude_control.h"
#include "control/depth_control.h"
#include "control/mixer.h"
#include "control/pid.h"
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
void nav_timing::section(Section s, uint32_t) { assert(s == Mix); }
#endif

Params g_params{};
#if SROT_ENABLE_GEOMETRIC_FRAMES
#include "control/frames.h"
namespace mav_stream { void queueStatusText(uint8_t, const char*) {} }
#endif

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
                                  float thr, float fwd, float lat,
                                  bool recovering = false, bool directionValid = true) {
    float norm[NUM_THRUSTERS];
    const struct { bool pico_recovery_pending, direction_snapshot_valid; FlightMode mode; }
        in {recovering, directionValid, FlightMode::AUTO};
    mixer::Authority delivered;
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

#ifdef SROT_TEST_GEOMETRIC_DEFAULT
static_assert(SROT_ENABLE_GEOMETRIC_FRAMES == 1, "Production geometry selector must be enabled");
#endif

int main() {
    // 1. The number is the scale-down itself: forward 1.0 with yaw 0.5 drives one
    //    horizontal thruster to 1.5, so two thirds of that group is delivered.
    {
        gains();
        float out[NUM_THRUSTERS];
        mixer::Authority a;
        mixer::mix(0, 0, 0.5f, 0, 1.0f, 0, out, &a);
        assert(fabsf(a.yaw - 1.0f / 1.5f) < 1e-6f);
        assert(a.level == a.yaw);   // the speed model is told the push that was made
        assert(a.roll == 1.0f && a.pitch == 1.0f && a.heave == 1.0f);   // the other group is whole
        mixer::mix(0.5f, 0, 0, 1.0f, 0, 0, out, &a);
        assert(fabsf(a.heave - 1.0f / 1.5f) < 1e-6f && a.roll == a.heave && a.pitch == a.heave);
        assert(a.yaw == 1.0f);
        mixer::mix(0, 0, 0.2f, 0, 0.5f, 0, out, &a);                   // inside the limits
        assert(a.yaw == 1.0f && a.heave == 1.0f && a.level == 1.0f);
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
        depth::setAuthority(1.0f, 0);
    }
    assert(fabsf(depth::integral()) > 0.25f);                 // 0.3 m for 1 s

    // After a positive heave clip, a negative correction may integrate.
    // FRAME_REVERSE is downstream of the PID and preserves this decision.
    for (float reverse : {0.0f, 1.0f}) {
        gains();
        g_params.frame_reverse = reverse;
        host_millis = 1000;
        depth::reset(.7f);
        depth::setPressureSampleStamp(millis());
        depth::update(0, .7f, DT, tgt);
        depth::setTarget(.9f);
        host_millis += 50;
        depth::setPressureSampleStamp(millis());
        const auto clipped = flightMix(1, 0, 0, .5f, 0, 0);
        assert(clipped.heave > 0 && clipped.heave < PID::AUTHORITY_CUT);
        assert(depth::update(0, .8f, DT, tgt) < 0);
        assert(depth::integralOutput() < 0);

        // During a fast ascent, damping can temporarily make the net heave
        // demand negative while positive depth error calls for more ascent.
        // A prior positive clip must still inhibit that positive integral.
        depth::reset(1.1f);
        g_params.depth_d = .1f;
        host_millis += 50;
        depth::setPressureSampleStamp(millis());
        depth::update(0, 1.1f, DT, tgt);
        depth::setTarget(.8f);
        host_millis += 50;
        depth::setPressureSampleStamp(millis());
        flightMix(1, 0, 0, .5f, 0, 0);
        assert(depth::update(0, .9f, DT, tgt) < 0);
        assert(depth::integralOutput() == 0);
    }
    depth::setPressureSampleStamp(0);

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

    // 9. A low pack. Compensation divides the duty by the pack fraction, so a thruster
    //    asked for more than the pack can make would be clipped alone. Allocation stops
    //    at what the pack delivers instead: the wrench keeps its direction, the cut is
    //    reported, and no duty passes 1.
    {
        gains();
        g_params.mot_bat_v_max = 16.8f; g_params.mot_bat_v_min = 12.0f;
        g_params.mot_thst_expo = 0.65f; g_params.mot_spin_min = 0.15f;
        float full[NUM_THRUSTERS], low[NUM_THRUSTERS];
        mixer::Authority a;
        mixer::setBatteryVoltage(16.8f, DT);
        mixer::mix(0, 0, 0.5f, 0, 1.0f, 0, full, &a);
        assert(fabsf(a.yaw - 1.0f / 1.5f) < 1e-6f);               // a full pack changes nothing
        mixer::setBatteryVoltage(0.0f, DT);                       // disarmed: forget it
        assert(mixer::batteryScale() == 0.0f);
        mixer::setBatteryVoltage(13.2f, DT);
        const float v = mixer::batteryScale();
        assert(fabsf(v - 13.2f / 16.8f) < 1e-6f);
        const float limit = 0.35f * v + 0.65f * v * v;            // forward(v, 0.65)
        mixer::mix(0, 0, 0.5f, 0, 1.0f, 0, low, &a);
        assert(fabsf(a.yaw - limit / 1.5f) < 1e-6f);              // the pack's cut is in the report
        for (int m = 0; m < NUM_THRUSTERS; ++m) {
            assert(fabsf(low[m]) <= limit + 1e-6f);
            assert(fabsf(low[m] - full[m] * limit) < 1e-6f);      // same direction, scaled once
            assert(mixer::oneToDshot(low[m], 1) <= 2047 && mixer::oneToDshot(low[m], 1) >= 48);
        }
        // Inside what the pack can make nothing is cut, and the duty is the full-pack
        // duty divided by the pack fraction.
        mixer::mix(0, 0, 0.1f, 0, 0.4f, 0, low, &a);
        assert(a.yaw == 1.0f && a.heave == 1.0f);

        // 10. The source drops out while armed: the value stands, so thrust does not
        //     step. It comes back: filtered from the held value, no snap.
        mixer::setBatteryVoltage(0.0f, DT, true);
        assert(mixer::batteryScale() == v);
        for (float missing : {NAN, INFINITY, -INFINITY}) {
            mixer::setBatteryVoltage(missing, DT, true);
            assert(mixer::batteryScale() == v);
        }
        mixer::setBatteryVoltage(16.8f, DT, true);
        assert(mixer::batteryScale() > v && mixer::batteryScale() < v + 0.01f);
        for (float missing : {NAN, INFINITY, -INFINITY}) {
            mixer::setBatteryVoltage(missing, DT, false);
            assert(mixer::batteryScale() == 0.0f);
            mixer::setBatteryVoltage(13.2f, DT, true);
            assert(fabsf(mixer::batteryScale() - v) < 1e-6f);
        }
        for (float invalid : {NAN, INFINITY, -INFINITY}) {
            g_params.mot_bat_v_max = invalid;
            mixer::setBatteryVoltage(13.2f, DT, true);
            assert(mixer::batteryScale() == 0.0f);
            g_params.mot_bat_v_max = 16.8f;
            mixer::setBatteryVoltage(13.2f, DT, true);
            g_params.mot_bat_v_min = invalid;
            mixer::setBatteryVoltage(13.2f, DT, true);
            assert(mixer::batteryScale() == 0.0f);
            g_params.mot_bat_v_min = 12.0f;
            mixer::setBatteryVoltage(13.2f, DT, true);
        }
#if SROT_ENABLE_GEOMETRIC_FRAMES
        mixer::selectFrame(frames::CLASS_ARATI7);
        assert(mixer::activeFrameClass() == frames::CLASS_ARATI7);
        float ascend[NUM_THRUSTERS]{};
        mixer::mix(0, 0, 0, 1.0f, 0, 0, ascend);
        mixer::VerticalPreview vertical;
        mixer::previewVertical(ascend, vertical);
        assert(vertical.count == 4 && vertical.sign_agree == 4);
        assert(vertical.up_sum > 0.0f);
        assert(ascend[7] == 0.0f);
        for (int priority : {0, 1}) {
            g_params.alloc_prio = priority;
            mixer::setBatteryVoltage(0, DT);
            mixer::setBatteryVoltage(16.8f, DT);
            mixer::Authority full_authority;
            mixer::mix(.3f, .4f, .5f, .6f, .8f, .4f, full, &full_authority);
            float peak = 0;
            for (float demand : full) peak = fmaxf(peak, fabsf(demand));
            assert(peak > limit);
            mixer::setBatteryVoltage(0, DT);
            mixer::setBatteryVoltage(13.2f, DT);
            mixer::mix(.3f, .4f, .5f, .6f, .8f, .4f, low, &a);
            const float scale = limit / peak;
            for (int m = 0; m < NUM_THRUSTERS; ++m) {
                assert(fabsf(low[m]) <= limit + 1e-6f);
                assert(fabsf(low[m] - full[m] * scale) < 1e-6f);
            }
            assert(full[7] == 0 && low[7] == 0);
            assert(fabsf(a.roll - full_authority.roll * scale) < 1e-6f);
            assert(fabsf(a.pitch - full_authority.pitch * scale) < 1e-6f);
            assert(fabsf(a.yaw - full_authority.yaw * scale) < 1e-6f);
            assert(fabsf(a.heave - full_authority.heave * scale) < 1e-6f);
        }
        mixer::selectFrame(0);
        mixer::mix(0, 0, 0, 1.0f, 0, 0, ascend);
        mixer::previewVertical(ascend, vertical);
        assert(vertical.count == 4 && vertical.sign_agree == 4);
        assert(vertical.up_sum > 0.0f);
        assert(vertical.first < 0.0f);
#endif
        mixer::setBatteryVoltage(0.0f, DT, false);                // disarmed with no source
        assert(mixer::batteryScale() == 0.0f);
        g_params.mot_bat_v_max = 0.0f;                            // switched off wins over hold
        mixer::setBatteryVoltage(13.2f, DT, true);
        assert(mixer::batteryScale() == 0.0f);
    }

    gains();
    for (int i = 0; i < 1000; ++i) {
        const float demand = attitude::rateAxis(2, .2f, 0, DT);
        const auto cut = flightMix(0, 0, demand, 0, 0, 0, true);
        assert(cut.roll == 0 && cut.pitch == 0 && cut.yaw == 0 && cut.heave == 0);
    }
    assert(attitude::rateIntegralOutput(2) < .001f);

    gains();
    const auto noDirection = flightMix(0, 0, 0, 0, 0, 0, false, false);
    assert(noDirection.roll == 0 && noDirection.pitch == 0 &&
           noDirection.yaw == 0 && noDirection.heave == 0);
    depth::update(0, 1.3f, DT, tgt);
    assert(depth::integralOutput() == 0);

#if SROT_ENABLE_GEOMETRIC_FRAMES
    mixer::selectFrame(frames::CLASS_ARATI5);
    gains();
    for (int i = 0; i < 500; ++i) {
        const auto neutral = flightMix(0, 0, 0, 0, 0, 0);
        assert(neutral.roll == 0 && neutral.pitch == 1 && neutral.yaw == 1 && neutral.heave == 1);
        const float roll = attitude::rateAxis(0, .35f, 0, DT);
        const float pitch = attitude::rateAxis(1, .1f, 0, DT);
        flightMix(roll, pitch, 0, 0, 0, 0);
    }
    assert(attitude::rateIntegralOutput(0) == 0 && attitude::rateIntegralOutput(1) > .09f);

    // Arati has all six axes, including independent roll and heave.
    mixer::selectFrame(frames::CLASS_ARATI);
    const auto arati = flightMix(0, 0, 0, 0, 0, 0);
    assert(arati.roll == 1 && arati.pitch == 1 && arati.yaw == 1 && arati.heave == 1);
    const auto aratiClipped = flightMix(1, 1, 0, .5f, 0, 0);
    assert(aratiClipped.heave < PID::AUTHORITY_CUT);
    depth::update(0, 1.5f, DT, tgt);
    assert(depth::integralOutput() == 0);
#endif

    printf("authority: unaware integrator %.3f, told %.5f; unwinds while cut; untouched inside limits\n",
           unaware, aware);
    return 0;
}
