#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"

SystemState g_state;
Params g_params{};
namespace mav_stream { void queueStatusText(uint8_t,const char*) {} }
namespace mav_commands {
bool gcsLinkOk() { return true; }
bool companionLost() { return false; }
}
namespace autotune { void abort() {} }
namespace motor_tune { void abort() {} }

struct SurfaceInput {
    FlightMode mode = FlightMode::SURFACE;
    bool armed = true, leak = false, depth_ok = true;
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
