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
                 uint32_t elapsed = 250) {
    host_millis += elapsed;
    return autotune::update(roll, pitch, yaw, gx, gy, gz, depth,
        .002f, host_millis, roll_out, pitch_out, yaw_out, heave_out);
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
    for (int phase = 0; phase < autotune::N_PHASES; ++phase)
        for (int term = 0; term < 3; ++term)
            if (autotune::GAIN_FIELDS[phase][term])
                *autotune::GAIN_FIELDS[phase][term] = .01f * (phase + term + 1);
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
    assert(!tick(0, 0, 0, 0, 0, 0, 1, 21000));
    assert(g_params.rat_rll_p == original.rat_rll_p && saves == 0);
    assert(std::string(autotune::failureReason()).find("measurement failed") != std::string::npos);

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
    puts("autotune: hysteretic relay, abort/failure rollback, unrelated fields and successful commit PASS");
}
