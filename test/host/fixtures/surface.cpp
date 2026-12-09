#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"

SystemState g_state;
Params g_params{};
namespace mav_stream { void queueStatusText(uint8_t,const char*) {} }
static bool gcs_alive = true, companion_lost = false;
namespace mav_commands {
bool gcsLinkOk() { return gcs_alive; }
bool companionLost() { return companion_lost; }
}
namespace autotune { void abort() {} }
namespace motor_tune { void abort() {} }

struct SurfaceInput {
    FlightMode mode = FlightMode::SURFACE;
    bool armed = true, leak = false, depth_ok = true, companion_pilot = false, test_override = false;
    float depth = 0.1f, thr_volts = 0.0f;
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
    in.mode = FlightMode::AUTO;
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE);
    latched = false; g_state.control.failsafe_surface = false;
    in.mode = FlightMode::DEPTH_HOLD; in.companion_pilot = true;
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE);
    latched = false; g_state.control.failsafe_surface = false;
    in.mode = FlightMode::MANUAL; in.companion_pilot = false;
    gcs_alive = false;
    step(in, latched);
    assert(latched && in.mode == FlightMode::SURFACE);
    latched = false; g_state.control.failsafe_surface = false;
    gcs_alive = true; companion_lost = false;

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
