#include <cassert>
#include <cstdio>
#include <cstring>
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "control/pattern.h"

SystemState g_state;
Params g_params{};
namespace mav_stream {
void sendStatusText(uint8_t, const char*) {}
void queueStatusText(uint8_t, const char*) {}
}
static uint8_t s_cmd_src_sys = 255, s_cmd_src_comp = 191;

#include "pattern_admission.inc"
static uint8_t command(uint16_t command, const float p[7]) {
    switch (command) {
#include "pattern_commands.inc"
    default: return MAV_RESULT_UNSUPPORTED;
    }
}

static bool tick(float yaw_rate, float depth, bool fresh, uint32_t dt_ms = 20) {
    host_millis += dt_ms;
    float roll = 0, pitch = 0, yaw = 0, heave = 0;
    const bool running = pattern::update(0, 0, 0, 0, 0, yaw_rate, depth,
        dt_ms / 1000.0f, host_millis, fresh, roll, pitch, yaw, heave);
    if (!running) assert(roll == 0 && pitch == 0 && yaw == 0 && heave == 0);
    return running;
}

int main() {
    g_state.initMutexes();
    host_millis = 100;
    g_params.headroom_depth = 0.5f;
    g_params.stunt_spin_cnt = 1;
    g_params.stunt_rate = 90;
    g_state.sensors.baro_valid = true;
    g_state.sensors.baro_stamp_ms = host_millis;
    g_state.sensors.depth_m = 0.2f;
    g_state.control.armed = true;
    const float p[7]{};
    assert(command(MAV_CMD_USER_1, p) == MAV_RESULT_DENIED);
    assert(command(MAV_CMD_USER_4, p) == MAV_RESULT_DENIED);
    g_state.sensors.depth_m = 1.0f;
    host_millis += DEPTH_STALE_MS;
    assert(command(MAV_CMD_USER_1, p) == MAV_RESULT_DENIED);
    g_state.sensors.baro_stamp_ms = host_millis;
    g_state.mtx_sensors->fail_next = 1;
    assert(command(MAV_CMD_USER_4, p) == MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.control.mode = FlightMode::SURFACE;
    assert(command(MAV_CMD_USER_1, p) == MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.control.mode = FlightMode::MANUAL;
    assert(command(MAV_CMD_USER_4, p) == MAV_RESULT_IN_PROGRESS);

    pattern::start(.5f, 1, 0);
    for (int i = 0; i < 700; ++i) assert(tick(i % 2 ? 1.0f : -1.0f, 1, true));
    assert(pattern::step() == PatternStep::TURN_360);
    assert(!tick(0, 1, true, 16000));
    assert(pattern::step() == PatternStep::FAILED);
    assert(strstr(pattern::failureReason(), "turn timeout"));
    pattern::start(.5f, 1, 0);
    for (int i = 0; i < 220; ++i) assert(tick(1.5f, 1, true));
    assert(pattern::step() == PatternStep::HEADROOM);
    assert(!tick(0, 1, true, 30000));
    assert(pattern::step() == PatternStep::FAILED);
    assert(strstr(pattern::failureReason(), "depth timeout"));
    pattern::start(.5f, 1, 0);
    assert(!tick(0, 1, false));
    assert(pattern::step() == PatternStep::FAILED);
    puts("pattern: fresh surface clearance required; wrong-turn, depth timeout and sensor loss stop");
}
