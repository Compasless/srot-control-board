#include <cassert>
#include <vector>
#include <cstdio>
#include <utility>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
SystemState g_state;
Params g_params{};
static std::vector<mavlink_message_t> sent;
static bool accept_tx = true;
namespace mav {
bool tx(const mavlink_message_t& msg) {
    if (!accept_tx) return false;
    sent.push_back(msg);
    return true;
}
}
namespace mav_stream {
#include "requested_messages.inc"
}
static int64_t esp_timer_get_time() { return 5432109876LL; }
#include "timesync.inc"
#include "integer_range.inc"
static unsigned boot_requests = 0;
static void announceBoot() { ++boot_requests; }
static uint8_t command(float id) {
    const float p[7] = {id};
    switch (MAV_CMD_REQUEST_MESSAGE) {
#include "request_case.inc"
    default: return MAV_RESULT_UNSUPPORTED;
    }
}
static void handle(const mavlink_message_t& msg) {
    switch (msg.msgid) {
#include "timesync_case.inc"
    default: break;
    }
}
int main() {
    g_state.initMutexes();
    host_millis = 1000;
    g_state.sensors.imu_valid = true;
    g_state.sensors.imu_attitude_stamp_ms = g_state.sensors.imu_gyro_stamp_ms = host_millis;
    g_state.sensors.imu_gravity_stamp_ms = g_state.sensors.imu_linear_stamp_ms = host_millis;
    g_state.sensors.baro_valid = true;
    g_state.sensors.baro_stamp_ms = 1000;
    g_state.sensors.depth_m = 2;
    for (uint32_t id : {MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_ATTITUDE,
                       MAVLINK_MSG_ID_SCALED_IMU2, MAVLINK_MSG_ID_SCALED_PRESSURE2,
                       MAVLINK_MSG_ID_VFR_HUD, MAVLINK_MSG_ID_SYS_STATUS,
                       MAVLINK_MSG_ID_POWER_STATUS, MAVLINK_MSG_ID_AUTOPILOT_VERSION}) {
        sent.clear();
        assert(command((float)id) == MAV_RESULT_ACCEPTED);
        assert(sent.size() == 1 && sent[0].msgid == id);
    }
    sent.clear();
    for (float id : {-1.f, -2.f, .5f, 16777216.f}) assert(command(id) == MAV_RESULT_DENIED);
    assert(command(MAVLINK_MSG_ID_GPS_RAW_INT) == MAV_RESULT_UNSUPPORTED);
    assert(sent.empty());
    assert(command(MAVLINK_MSG_ID_STATUSTEXT) == MAV_RESULT_ACCEPTED && boot_requests == 1);
    sent.clear();
    g_state.sensors.imu_gravity_stamp_ms = host_millis - IMU_STALE_MS;
    assert(command(MAVLINK_MSG_ID_SCALED_IMU2) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(sent.empty());
    assert(command(MAVLINK_MSG_ID_ATTITUDE) == MAV_RESULT_ACCEPTED);
    g_state.sensors.imu_gravity_stamp_ms = host_millis;
#ifdef SROT_FUSED_DISTANCE
    sent.clear();
    g_state.sensors.imu_linear_stamp_ms = 0;
    assert(command(MAVLINK_MSG_ID_SCALED_IMU2) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(sent.empty());
    g_state.sensors.imu_linear_stamp_ms = host_millis;
#endif
    sent.clear();
    accept_tx = false;
    assert(command(MAVLINK_MSG_ID_HEARTBEAT) == MAV_RESULT_TEMPORARILY_REJECTED);
    accept_tx = true;
    g_state.mtx_control->fail_next = 1;
    assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.mtx_sensors->fail_next = 1;
    assert(command(MAVLINK_MSG_ID_ATTITUDE) == MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.sensors.imu_valid = false;
    assert(command(MAVLINK_MSG_ID_ATTITUDE) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(command(MAVLINK_MSG_ID_SCALED_IMU2) == MAV_RESULT_TEMPORARILY_REJECTED);
    host_millis += DEPTH_STALE_MS;
    assert(command(MAVLINK_MSG_ID_VFR_HUD) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(command(MAVLINK_MSG_ID_SCALED_PRESSURE2) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(sent.empty());

    // The shared encoders are also called directly by scheduled/parameter-download paths.
    mav_stream::Snap snap;
    snap.sensors_valid = true;
    assert(!mav_stream::sendAttitude(snap, 1));
    assert(!mav_stream::sendScaledImu(snap, 1));
    snap.imu_ok = true;
    assert(mav_stream::sendAttitude(snap, 1)); // a valid level zero remains valid
    snap.grz = 9.80665f;
    assert(!mav_stream::sendScaledImu(snap, 1));
    snap.acceleration_ok = true;
    assert(mav_stream::sendScaledImu(snap, 1));
    mavlink_scaled_imu2_t imu;
    mavlink_msg_scaled_imu2_decode(&sent.back(), &imu);
    assert(imu.zacc == 1000 && imu.temperature == 0);
    sent.clear();
    snap.gx = NAN;
    assert(!mav_stream::sendAttitude(snap, 1) && !mav_stream::sendScaledImu(snap, 1));
    snap.gx = 1e30f;
    assert(!mav_stream::sendScaledImu(snap, 1));
    snap.gx = 0;
    assert(!mav_stream::sendVfrHud(snap) && !mav_stream::sendScaledPressure(snap, 1));
    snap.depth_ok = true;
    snap.depth = 2;
    snap.yaw = -1e20f;
    assert(mav_stream::sendVfrHud(snap));
    mavlink_vfr_hud_t hud;
    mavlink_msg_vfr_hud_decode(&sent.back(), &hud);
    assert(hud.alt == -2 && hud.heading >= 0 && hud.heading <= 360);
    sent.clear();
    snap.depth = NAN;
    assert(!mav_stream::sendVfrHud(snap));
    snap.wtemp = INFINITY;
    assert(!mav_stream::sendScaledPressure(snap, 1));
    snap.sensors_valid = false;
    assert(!mav_stream::sendAttitude(snap, 1) && !mav_stream::sendScaledImu(snap, 1));
    assert(sent.empty());

    for (auto target : {std::pair<uint8_t,uint8_t>{0,0}, {MAV_SYSTEM_ID,MAV_COMPONENT_ID}}) {
        mavlink_message_t request;
        mavlink_msg_timesync_pack(255, 191, &request, 0, 9876543210987LL, target.first, target.second);
        handle(request);
        assert(sent.size() == 1 && sent[0].msgid == MAVLINK_MSG_ID_TIMESYNC);
        mavlink_timesync_t response;
        mavlink_msg_timesync_decode(&sent[0], &response);
        assert(response.tc1 == esp_timer_get_time() * 1000);
        assert(response.ts1 == 9876543210987LL);
        assert(response.target_system == 255 && response.target_component == 191);
        sent.clear();
        mavlink_msg_timesync_pack(255, 191, &request, 1, 123, target.first, target.second);
        handle(request);
        assert(sent.empty());
    }
    for (auto target : {std::pair<uint8_t,uint8_t>{2,0}, {0,2}}) {
        mavlink_message_t request;
        mavlink_msg_timesync_pack(255, 191, &request, 0, 123, target.first, target.second);
        handle(request);
        assert(sent.empty());
    }
    puts("one-shot supported IDs, refusal, health/TX admission and targeted boot-ns TIMESYNC PASS");
}
