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
#include "velocity_receiver.inc"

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
    host_millis = 1000;

    g_state.mtx_control->fail_next = 1;
    sample(900000);
    assert(s_speed_bench.accepted == 1 && s_speed_bench.rejected == 0);
    reportBenchVelocity(host_millis);
    assert(g_state.control.companion_velocity.capture_us == 0);
    host_millis += 10;
    reportBenchVelocity(host_millis);
    assert(g_state.control.companion_velocity.capture_us == 900000);

    // Publication retries also run inside the telemetry report's 200 ms rate limit.
    g_state.control.armed = true;
    sample(950000);
    sample(2000000);
    g_state.mtx_control->fail_next = 1;
    reportBenchVelocity(++host_millis);
    assert(g_state.control.companion_velocity.capture_us == 900000);
    reportBenchVelocity(++host_millis);
    assert(g_state.control.companion_velocity.capture_us == 950000);
    assert(g_state.control.companion_velocity.accepted == 2);
    assert(g_state.control.companion_velocity.rejected == 1);

    // A burst keeps every admission count and hands the latest sample to control.
    for (uint64_t stamp = 951000; stamp <= 960000; stamp += 1000) sample(stamp);
    sample(970000, 191);
    sample(980000, MAV_COMP_ID_CAMERA, NAN);
    reportBenchVelocity(++host_millis);
    assert(g_state.control.companion_velocity.capture_us == 960000);
    assert(g_state.control.companion_velocity.accepted == 12);
    assert(g_state.control.companion_velocity.rejected == 3);

    sample(990000);
    g_state.mtx_control->fail_next = 1;
    reportBenchVelocity(++host_millis);
    host_millis = 1500;
    reportBenchVelocity(host_millis);
    assert(g_state.control.companion_velocity.capture_us == 990000);
    assert(!g_state.control.companion_velocity.fresh(esp_timer_get_time()));
    assert(g_state.mtx_control->misses == 3);
    puts("velocity receiver: mutex retry, armed/disarmed admissions, bursts and original capture freshness PASS");
}
