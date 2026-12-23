#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/mavlink_bridge.h"
#include "drivers/bar30.h"

SystemState g_state;
static unsigned announcements = 0;
static unsigned depth_updates = 0;
namespace mav_stream {
void queueStatusText(uint8_t, const char*) { ++announcements; }
}
namespace bar30 {
float depthAt(float surface) {
    ++depth_updates;
    return (1000.0f - surface) / 98.0f;
}
bool healthy() { return true; }
}

static bar30::Sample sample(bool baro_new = true, uint32_t stamp = 120, float mbar = 1000) {
    bar30::Sample baro;
    baro.pressure_mbar = mbar;
    baro.depth_m = -.135f;
    baro.stamp_ms = stamp;
    float baro_zero = 1013.25f;
    host_max_lock_wait_ticks = 0;
#include "baro_zero.inc"
    assert(host_max_lock_wait_ticks <= pdMS_TO_TICKS(2));
    auto& s = g_state.sensors;
#include "baro_publish.inc"
    return baro;
}

int main() {
    g_state.initMutexes();
    host_millis = 148;
    g_state.control.armed = true;
    sample();
    assert(g_state.cal.baro_zero_mbar == 0 && announcements == 0);
    g_state.control.armed = false;
    g_state.mtx_cal->fail_next = 1;
    sample();
    assert(g_state.cal.baro_zero_mbar == 0 && announcements == 0);
    g_state.mtx_cal->fail_on_take = 2; // allow the absence read, refuse the commit
    sample();
    assert(g_state.cal.baro_zero_mbar == 0 && announcements == 0 && depth_updates == 0);
    sample(false);
    assert(g_state.cal.baro_zero_mbar == 0 && depth_updates == 0);
    // A board that restarts half a metre down is not at the surface.
    sample(true, 120, 1013.25f + 0.5f * 98.0f);
    assert(g_state.cal.baro_zero_mbar == 0 && announcements == 0);
    const auto zeroed = sample();
    assert(g_state.cal.baro_zero_mbar == 1000 && zeroed.depth_m == 0);
    assert(announcements == 1 && depth_updates == 1);
    assert(g_state.sensors.baro_stamp_ms == 120 && g_state.sensors.depth_m == 0);
    assert(!g_state.cal.persist_pending);
    sample(false, 145);
    assert(g_state.sensors.baro_stamp_ms == 120);
    sample();
    assert(announcements == 1 && depth_updates == 1);
    host_millis = 4;
    sample(true, 0);
    assert(g_state.sensors.baro_stamp_ms == 1); // zero means no sample
    puts("baro_zero: armed and busy snapshots defer, accepted zero rebases the same sample without another conversion, once per boot and unsaved");
}
