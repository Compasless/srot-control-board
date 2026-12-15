#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include "comms/params.h"
#include "comms/mavlink_bridge.h"

Params g_params{};
static unsigned saves = 0;
static std::vector<std::string> notices;
namespace params { void requestSaveAll() { ++saves; } }
namespace ui_log { void set(const char*) {} }
namespace mav_stream {
void queueStatusText(uint8_t, const char* text) { notices.emplace_back(text); }
}
#include "control/autotune.cpp"

static float roll_out, pitch_out, yaw_out, heave_out;
static bool tick(float roll = 0, float pitch = 0, float yaw = 0,
                 float gx = 0, float gy = 0, float gz = 0, float depth = 1,
                 uint32_t elapsed = 250, bool depthFresh = true) {
    host_millis += elapsed;
    return autotune::update(roll, pitch, yaw, gx, gy, gz, depth,
        depthFresh, .002f, host_millis, roll_out, pitch_out, yaw_out, heave_out);
}

static void finishCurrentPhase() {
    const int phase = autotune::s_phase;
    tick();
    for (int half = 0; half < 16 && autotune::s_phase == phase; ++half) {
        const float signal = (half % 2) ? -.2f : .2f;
        if (phase <= autotune::P_RATE_YAW)
            tick(0, 0, 0, phase == 0 ? signal : 0, phase == 1 ? signal : 0,
                 phase == 2 ? signal : 0);
        else if (phase <= autotune::P_ANG_YAW)
            tick(phase == 3 ? signal : 0, phase == 4 ? signal : 0,
                 phase == 5 ? signal : 0);
        else
            tick(0, 0, 0, 0, 0, 0, 1 + signal);
    }
    assert(autotune::s_phase != phase);
}

int main() {
    host_millis = 100;
    g_params.atune_axes = 1;
    g_params.rat_rll_p = .025f;
    g_params.rat_rll_i = .01f;
    g_params.rat_rll_d = 0;
    autotune::start(true);
    autotune::applyGains(autotune::P_RATE_ROLL, 100.f, 1.f);
    assert(g_params.rat_rll_p == .1f && g_params.rat_rll_i == .04f);
    assert(g_params.rat_rll_d == 0);
    // A second estimate must still use the run-start gains.
    autotune::applyGains(autotune::P_RATE_ROLL, .001f, 1.f);
    assert(g_params.rat_rll_p == .00625f && g_params.rat_rll_i == .0025f);
    autotune::abort();
    assert(g_params.rat_rll_p == .025f);
    g_params.rat_rll_d = .2f; // lower bound .05 exceeds family ceiling .04
    autotune::start(true);
    assert(!autotune::applyGains(autotune::P_RATE_ROLL, 100.f, 1.f));
    assert(g_params.rat_rll_p == .025f && g_params.rat_rll_i == .01f);
    autotune::abort();
    g_params.depth_p = 2;
    g_params.depth_i = .1f;
    g_params.depth_d = 1;
    g_params.atune_axes = 8;
    autotune::start(true);
    autotune::applyGains(autotune::P_DEPTH, 4.0f, 2.0f);
    assert(fabsf(g_params.depth_d - .88f) < 1e-5f);
    assert(g_params.depth_i == .4f);
    autotune::abort();
    for (int phase = 0; phase < autotune::N_PHASES; ++phase)
        for (int term = 0; term < 3; ++term)
            if (autotune::GAIN_FIELDS[phase][term])
                *autotune::GAIN_FIELDS[phase][term] = .01f * (phase + term + 1);
    g_params.depth_d = 1;
    autotune::start(true);
    autotune::applyGains(autotune::P_DEPTH, 10.0f, 2.0f);
    assert(g_params.depth_d == 1.0f);  // the depth D ceiling, which admits the default
    autotune::abort();
    g_params.atune_axes = 15;
    const Params original = g_params;
    g_params.rgb_brightness = 17;

    autotune::start(true);
    tick(0, 0, 0, .1f);
    assert(roll_out < 0);
    tick(0, 0, 0, -.01f);
    assert(roll_out < 0);
    tick(0, 0, 0, -.1f);
    assert(roll_out > 0);
    tick(0, 0, 0, .01f);
    assert(roll_out > 0);
    autotune::abort();

    autotune::start(true);
    finishCurrentPhase();
    assert(g_params.rat_rll_p != original.rat_rll_p);
    g_params.rgb_brightness = 42;
    autotune::abort();
    assert(g_params.rat_rll_p == original.rat_rll_p);
    assert(g_params.rat_rll_i == original.rat_rll_i);
    assert(g_params.rat_rll_d == original.rat_rll_d);
    assert(g_params.rgb_brightness == 42 && saves == 0);
    assert(autotune::failureReason());

    autotune::start(true);
    finishCurrentPhase();
    tick();
    assert(tick(0, 0, 0, 0, 0, 0, 1, 21000));
    assert(autotune::s_phase == autotune::P_RATE_YAW);
    assert(g_params.rat_rll_p != original.rat_rll_p && saves == 0);
    finishCurrentPhase();
    finishCurrentPhase();
    assert(autotune::s_phase == autotune::P_ANG_YAW);
    finishCurrentPhase();
    finishCurrentPhase();
    assert(g_params.rat_pit_p == original.rat_pit_p && g_params.ang_pit_p == original.ang_pit_p);
    assert(g_params.ang_yaw_p != original.ang_yaw_p && saves == 1);
    assert(std::string(autotune::failureReason()).find("partial") != std::string::npos);
    assert(roll_out == 0 && pitch_out == 0 && yaw_out == 0 && heave_out == 0);
    saves = 0;

    autotune::start(true);
    for (int phase = 0; phase < autotune::N_PHASES; ++phase) finishCurrentPhase();
    assert(saves == 1 && !autotune::failureReason());
    const float accepted_roll = g_params.rat_rll_p;
    const float accepted_depth = g_params.depth_p;
    autotune::abort();
    assert(g_params.rat_rll_p == accepted_roll && g_params.depth_p == accepted_depth);

    autotune::start(false);
    for (int phase = 0; phase < 6; ++phase) finishCurrentPhase();
    assert(!tick() && saves == 2 && !autotune::failureReason());
    assert(g_params.depth_p == accepted_depth);
    for (int axis = 0; axis < 4; ++axis) {
        g_params = original;
        g_params.atune_axes = 1 << axis;
        const unsigned before = saves;
        autotune::start(true);
        assert(autotune::progress() == 0);
        assert(autotune::s_phase == (axis == 3 ? 6 : axis));
        g_params.atune_axes = 15; // only affects the next run
        finishCurrentPhase();
        if (axis != 3) {
            assert(autotune::s_phase == 3 + axis);
            assert(autotune::progress() == .5f);
            finishCurrentPhase();
        }
        assert(!tick() && !autotune::failureReason() && saves == before + 1);
        assert((g_params.depth_p != original.depth_p) == (axis == 3));
        assert((g_params.rat_rll_p != original.rat_rll_p) == (axis == 0));
        assert((g_params.ang_pit_p != original.ang_pit_p) == (axis == 1));
        assert((g_params.ang_yaw_p != original.ang_yaw_p) == (axis == 2));
    }
    g_params = original;
    const unsigned before = saves;
    g_params.atune_axes = 8;
    autotune::start(false);
    assert(!tick() && autotune::failureReason() && saves == before && heave_out == 0);
    g_params.atune_axes = 1;
    autotune::start(true);
    tick();
    assert(!tick(0, 0, 0, 0, 0, 0, 1, 21000));
    assert(autotune::failureReason() && saves == before && roll_out == 0);
    autotune::start(true);
    finishCurrentPhase();
    assert(!tick(0, 0, 0, 0, 0, 0, 1, 2, false));
    assert(g_params.rat_rll_p == original.rat_rll_p && saves == before);
    assert(autotune::failureReason() && heave_out == 0);
    autotune::start(true);
    finishCurrentPhase();
    tick();
    assert(!tick(0, 0, 0, 0, 0, 0, 1, 21000));
    assert(saves == before + 1 && autotune::failureReason());
    assert(g_params.rat_rll_p != original.rat_rll_p && g_params.ang_rll_p == original.ang_rll_p);
    // An over-range rate ends the run without exciting another selected axis.
    g_params = original;
    autotune::start(true);
    for (int half = 0; half < 16 && autotune::s_phase == autotune::P_RATE_ROLL; ++half)
        tick(0, 0, 0, (half % 2) ? -.7f : .7f);
    assert(!tick() && autotune::failureReason() && saves == before + 1);
    assert(g_params.rat_rll_p == original.rat_rll_p);
    puts("autotune: limits, masks, independent phases, partial save and abort rollback PASS");
}
