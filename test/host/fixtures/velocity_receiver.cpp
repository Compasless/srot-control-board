#include <cassert>
#include <cstdio>
#define SROT_DISTANCE_CONTROL
#define SROT_FUSED_DISTANCE
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "comms/vision_speed_bench.h"

SystemState g_state;
Params g_params{};
static uint64_t esp_timer_get_time() { return uint64_t(host_millis) * 1000; }
namespace mav {
bool tx(const mavlink_message_t&) { return true; }
}
#include "comms/sightings.h"
#include "control/movement.h"
static target_track::Sighting seen;
static int sightings_taken = 0;
bool movement::offerSighting(const target_track::Sighting& s) { seen = s; ++sightings_taken; return true; }
#include "velocity_receiver.inc"

// LANDING_TARGET as Arati fills it: a bearing, then a place; and what is refused.
static void target(uint64_t stamp, bool placed, float mark = 1, uint8_t component = MAV_COMP_ID_CAMERA,
                   uint8_t system = 255, float bearing = .2f, uint8_t frame = MAV_FRAME_BODY_FRD) {
    const float q[4] = {.01f, .05f, 0, mark};
    mavlink_message_t msg;
    mavlink_msg_landing_target_pack(system, component, &msg, stamp, 7, frame, bearing, 0, 3.5f, 0, 0,
                                    .3f, -.1f, .4f, q, LANDING_TARGET_TYPE_VISION_OTHER, placed);
    inspectTarget(msg);
}
static void checkSightings() {
    host_millis = 1000;
    target(900000, false);
    assert(sightings_taken == 1 && seen.capture_us == 900000 && seen.name == 7 && !seen.placed && seen.bearing == .2f &&
           seen.range == 3.5f && seen.bearing_sd == .01f && seen.range_sd == .05f && seen.ahead == .3f && seen.right == -.1f);
    target(900001, true);
    assert(sightings_taken == 2 && seen.placed && seen.ahead == .3f && seen.right == -.1f && seen.ahead_sd == .01f &&
           seen.right_sd == .05f && seen.range == 0);
    target(900002, false, 0);                                  // not the board's clock
    target(900002, false, 1, 191);                             // not a camera
    target(900002, false, 1, MAV_COMP_ID_CAMERA, 1);           // not Arati
    target(1100000, false);                                    // from the future
    target(300000, false);                                     // too old to lay out
    target(900002, false, 1, MAV_COMP_ID_CAMERA, 255, NAN);
    target(900002, false, 1, MAV_COMP_ID_CAMERA, 255, .2f, MAV_FRAME_LOCAL_NED);
    assert(sightings_taken == 2);
    sightings::Queue<int, 4> q;
    int out = 0;
    for (int i = 0; i < 6; ++i) assert(q.put(i) == (i < 4));
    for (int i = 0; i < 4; ++i) assert(q.take(out) && out == i);
    assert(!q.take(out) && q.put(9) && q.take(out) && out == 9);
}

static void sample(uint64_t stamp, uint8_t component = MAV_COMP_ID_CAMERA,
                   float variance = 4e-6f) {
    float covariance[9] = {variance, 0, 0, 0, variance, 0, 0, 0, 1};
    mavlink_message_t msg;
    mavlink_msg_vision_speed_estimate_pack(255, component, &msg, stamp,
                                         .12f, -.03f, 0, covariance, 0);
    inspectBenchVelocity(msg);
}

int main() {
    g_state.initMutexes();
    g_params.fs_gcs_sysid = 255;
    g_params.fs_gcs_compid = 191;
    checkSightings();
    host_millis = 1000;
    auto& control = g_state.control.companion_velocity;

    // A busy lock at acceptance leaves the sample pending. The telemetry report
    // no longer delivers it (srot #226: it is skipped for a whole parameter
    // download); the delivery step on the next task pass does.
    g_state.mtx_control->fail_next = 1;
    sample(900000);
    assert(s_speed_bench.accepted == 1 && s_speed_bench.rejected == 0);
    assert(control.capture_us == 0 && s_velocity_mailbox.pending());
    reportBenchVelocity(host_millis);
    assert(control.capture_us == 0);
    deliverBenchVelocity();
    assert(control.capture_us == 900000 && s_velocity_mailbox.delivered() == 1);

    // With the lock free a sample reaches control on acceptance, armed or not.
    g_state.control.armed = true;
    sample(950000);
    assert(control.capture_us == 950000);
    sample(2000000);                                   // from the future: refused
    assert(control.capture_us == 950000);
    assert(s_speed_bench.accepted == 2 && s_speed_bench.rejected == 1);

    // A burst behind a busy lock: the newest replaces the pending one, counted,
    // and every admission is still counted by the receiver.
    g_state.mtx_control->fail_next = 1;
    for (uint64_t stamp = 951000; stamp <= 960000; stamp += 1000) sample(stamp);
    sample(970000, 191);                               // wrong component
    sample(980000, MAV_COMP_ID_CAMERA, NAN);           // invalid variance
    assert(control.capture_us == 960000);
    assert(s_speed_bench.accepted == 12 && s_speed_bench.rejected == 3);
    assert(s_velocity_mailbox.replaced() == 1 && s_velocity_mailbox.delivered() == 11);
    deliverBenchVelocity();                            // nothing new: nothing re-delivered
    assert(s_velocity_mailbox.delivered() == 11);

    // Freshness is judged on the original capture time, not on delivery.
    sample(990000);
    host_millis = 1500;
    deliverBenchVelocity();
    assert(control.capture_us == 990000);
    assert(!control.fresh(esp_timer_get_time()));
    assert(g_state.mtx_control->misses == 2);
    puts("velocity receiver: delivery outside telemetry, lock retry, newest-wins bursts, counts and original capture freshness PASS");
}
