#include <cassert>
#include "state_types.h"
#include "config.h"
#include "comms/params.h"

// The buzzer task's own arm/disarm edge. An ESC beacon requested on the arm
// edge reaches the DShot task, which reads the thruster snapshot's armed flag:
// that flag lags control.armed by a control tick, so the beacon can go out as
// "disarmed". The Pico then restarts its startup-neutral qualification, the arm
// lands while it is STARTING, and ThrusterRecovery reads that as a Pico recovery
// and forces SURFACE (bench, db1f9cf: 1 in 8 arms). Neither side can sound a
// beacon while armed, so the arm edge must never request one.
Params g_params{};
volatile bool g_thr_beep_req = false;
static int tones = 0;
namespace ui_log { void set(const char*) {} }

static void edge(bool armed, bool& prev_armed) {
    auto playIf = [](BuzzTone, uint8_t) { ++tones; };
#include "buzzer_arm_edge.inc"
}

int main() {
    g_params.thr_beep_en = 1.0f;
    bool prev_armed = false;
    edge(true, prev_armed);
    assert(prev_armed && tones == 1);
    assert(!g_thr_beep_req);
    edge(false, prev_armed);
    assert(!prev_armed && tones == 2);
    assert(!g_thr_beep_req);
    return 0;
}
