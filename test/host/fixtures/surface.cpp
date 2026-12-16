#include <cassert>
#include <cmath>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"

SystemState g_state;
Params g_params{};
#include <string>
#include <vector>
static std::vector<std::string> texts;
namespace mav_stream { void queueStatusText(uint8_t,const char* t) { texts.push_back(t); } }
static bool gcs_alive = true, companion_lost = false;
namespace mav_commands {
bool gcsLinkOk() { return gcs_alive; }
bool companionLost() { return companion_lost; }
bool companionSource(uint8_t system, uint8_t component) {
    return system == 255 && component == 191;
}
}
namespace autotune { void abort() {} }
namespace motor_tune { void abort() {} }
#include "companion_move_owner.inc"

struct SurfaceInput {
    FlightMode mode = FlightMode::SURFACE;
    bool armed = true, leak = false, depth_ok = true, companion_pilot = false;
    bool companion_move = false, test_override = false;
    float depth = 0.1f, thr_volts = 0.0f;
    float esc_temp_max = NAN;
    uint8_t esc_temp_motor = 0;
};

static void step(SurfaceInput& in, bool& s_fs_surface) {
    bool at_active = false, mt_active = false, g_mtune_active = false;
    bool prev_autotune = false, prev_mtune = false;
#include "surface.inc"
}

int main() {
    g_state.initMutexes();
    g_state.control.armed = true;
    g_state.control.mode = FlightMode::SURFACE;
    g_params.leak_en = 1;
    SurfaceInput in;
    bool latched = false;
    host_millis = 100;
    step(in, latched);
    host_millis += FS_SURFACE_HOLD_MS + 1;
    step(in, latched);
    assert(in.armed && !latched && !g_state.control.failsafe_surface);

    g_params.fs_gcs_enable = 1;
    companion_lost = true;
    for (const auto mode : {FlightMode::MANUAL, FlightMode::STABILIZE, FlightMode::ACRO,
                            FlightMode::DEPTH_HOLD, FlightMode::MOTOR_DETECT,
                            FlightMode::MOTOR_TUNE}) {
        in.mode = mode;
        step(in, latched);
        assert(in.mode == mode && !latched && in.armed);
    }
    in.companion_pilot = true;
    in.mode = FlightMode::MOTOR_DETECT;
    step(in, latched); assert(!latched);
    in.mode = FlightMode::MANUAL; in.test_override = true;
    step(in, latched); assert(!latched);
    in.test_override = false; in.companion_pilot = false;
    auto& control = g_state.control;
    in.mode = control.mode = FlightMode::AUTO;
    control.mv_seq = 1;
    control.mv_src_sys = 255;
    control.mv_src_comp = 190;
    assert(!companionOwnsAutoMove(control));
    step(in, latched);
    assert(in.mode == FlightMode::AUTO && !latched);
    // The shared owner changes after readInputs. The stale snapshot must not
    // surface the vehicle after Bondor has taken ownership.
    in.companion_move = true;
    step(in, latched);
    assert(control.mode == FlightMode::AUTO && !latched);
    control.mv_src_comp = 191;
    control.mv_retired_seq = control.mv_seq;
    assert(!companionOwnsAutoMove(control));
    control.mv_retired_seq = 0;
    control.mv_done_seq = control.mv_seq;
    assert(!companionOwnsAutoMove(control));
    control.mv_done_seq = 0;
    assert(companionOwnsAutoMove(control));
    g_state.mtx_control->fail_next = 1;
    step(in, latched);
    assert(control.mode == FlightMode::AUTO && !latched);
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE);
    latched = false; g_state.control.failsafe_surface = false;
    in.mode = control.mode = FlightMode::DEPTH_HOLD;
    control.pilot_source_valid = true;
    control.pilot_src_sys = 255;
    control.pilot_src_comp = 191;
    in.companion_pilot = true;
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE);
    latched = false; g_state.control.failsafe_surface = false;
    in.mode = control.mode = FlightMode::AUTO;
    in.companion_pilot = in.companion_move = false;
    control.mv_src_comp = 190;
    gcs_alive = false;
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE);
    latched = false; g_state.control.failsafe_surface = false;
    gcs_alive = true; companion_lost = false;

    // The depth floor: past FS_DEPTH_MAX for FS_DEPTH_HOLD_MS surfaces, a shorter
    // excursion or an unhealthy barometer does not, and 0 turns it off.
    g_params.fs_depth_max = 1.0f;
    in.mode = control.mode = FlightMode::DEPTH_HOLD;
    in.depth = 1.2f;
    step(in, latched);
    host_millis += FS_DEPTH_HOLD_MS - 1;
    step(in, latched);
    assert(!latched && in.mode == FlightMode::DEPTH_HOLD);
    in.depth = 0.9f; step(in, latched);                 // back above: the window restarts
    in.depth = 1.2f; step(in, latched);
    host_millis += FS_DEPTH_HOLD_MS - 1;
    step(in, latched);
    assert(!latched);
    in.depth_ok = false; host_millis += 5000; step(in, latched);
    assert(!latched);
    in.depth_ok = true; step(in, latched);
    host_millis += FS_DEPTH_HOLD_MS;
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE && g_state.control.failsafe_surface);
    latched = false; g_state.control.failsafe_surface = false;
    g_params.fs_depth_max = 0;
    in.mode = control.mode = FlightMode::DEPTH_HOLD;
    host_millis += 5000; step(in, latched);
    assert(!latched);
    in.depth = 0.1f;
    in.mode = control.mode = FlightMode::SURFACE;

    // ESC overheat with the default action: warn, repeat while past it, never surface.
    g_params.fs_esc_temp = 100.0f;
    g_params.fs_esc_temp_act = DEF_FS_ESC_TEMP_ACT;
    in.mode = control.mode = FlightMode::DEPTH_HOLD;
    texts.clear();
    in.esc_temp_max = 92.0f; in.esc_temp_motor = 7; host_millis += 1000; step(in, latched);
    assert(texts.size() == 1 && texts[0].find("ESC M7 at 92 C") == 0);
    in.esc_temp_max = 101.0f; step(in, latched);
    host_millis += FS_ESC_TEMP_HOLD_MS; step(in, latched);
    assert(!latched && in.mode == FlightMode::DEPTH_HOLD);
    assert(texts.size() == 2 && texts[1].find("warning only") != std::string::npos);
    host_millis += 1000; step(in, latched);
    assert(texts.size() == 2);                              // not every loop
    host_millis += FS_ESC_TEMP_REPEAT_MS; step(in, latched);
    assert(!latched && texts.size() == 3);                  // but again after the repeat
    in.esc_temp_max = 60.0f; host_millis += 1000; step(in, latched);

    // FS_ESC_TEMP_ACT 1: a NaN (no ESC reporting) never trips it, below the limit never
    // does, at the limit for less than the hold does not, for the hold it surfaces.
    g_params.fs_esc_temp_act = 1;
    in.mode = control.mode = FlightMode::DEPTH_HOLD;
    in.esc_temp_max = NAN; host_millis += 10000; step(in, latched);
    assert(!latched);
    in.esc_temp_max = 95.0f; in.esc_temp_motor = 7; host_millis += 10000; step(in, latched);
    assert(!latched);
    in.esc_temp_max = 100.0f; step(in, latched);
    host_millis += FS_ESC_TEMP_HOLD_MS - 1; step(in, latched);
    assert(!latched);
    in.esc_temp_max = 99.0f; step(in, latched);           // a cooler sample restarts the hold
    in.esc_temp_max = 100.0f; step(in, latched);
    host_millis += FS_ESC_TEMP_HOLD_MS - 1; step(in, latched);
    assert(!latched);
    host_millis += 1; step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE && g_state.control.failsafe_surface);
    latched = false; g_state.control.failsafe_surface = false;
    g_params.fs_esc_temp = 0;                               // off
    in.mode = control.mode = FlightMode::DEPTH_HOLD;
    host_millis += 10000; step(in, latched);
    assert(!latched);
    in.esc_temp_max = NAN;
    in.mode = control.mode = FlightMode::SURFACE;

    in.leak = true;
    step(in, latched);
    assert(in.armed && latched && g_state.control.failsafe_surface);
    in.leak = false;
    step(in, latched);
    host_millis += FS_SURFACE_HOLD_MS - 1;
    step(in, latched);
    assert(in.armed && g_state.control.armed);
    ++host_millis;
    g_state.mtx_control->fail_next = 1;
    step(in, latched);
    assert(!in.armed && g_state.control.armed);
    in.armed = true;   // The next input copy still carries the shared armed state.
    in.depth_ok = false;
    step(in, latched);
    assert(!in.armed && !g_state.control.armed);
    puts("surface: operator ascent stays armed until a leak latches and the shallow hold elapses");
}
