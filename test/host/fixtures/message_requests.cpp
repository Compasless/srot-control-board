#include <cassert>
#include <vector>
#include <cstdio>
#include <utility>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "control/body_frame.h"
#include "control/frames.h"
SystemState g_state;
Params g_params{};
static int active_frame = frames::CLASS_LEGACY_VECTORED8;
namespace mixer {
int activeFrameClass() { return active_frame; }
uint8_t activeOutputMask() {
    const auto* frame = frames::get(active_frame);
    return frame ? (uint8_t)((1u << frame->n) - 1u) : 0xff;
}
}
static std::vector<mavlink_message_t> sent;
static bool accept_tx = true;
static constexpr uint32_t ESP_APP_DESC_MAGIC_WORD = 0xABCD5432;
static struct { uint32_t magic_word; uint8_t app_elf_sha256[32]; } app_description {
    ESP_APP_DESC_MAGIC_WORD, {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16}
};
static const auto* esp_ota_get_app_description() { return &app_description; }
namespace mav {
RxDiagnostics rxDiagnostics() { return {1250, 7}; }
bool tx(const mavlink_message_t& msg) {
    if (!accept_tx) return false;
    sent.push_back(msg);
    return true;
}
}
static int64_t esp_timer_get_time();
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
    assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_ACCEPTED);
    mavlink_sys_status_t link_health;
    mavlink_msg_sys_status_decode(&sent.back(), &link_health);
    assert(link_health.drop_rate_comm==1250 && link_health.errors_comm==7);
    const uint32_t motors = MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    assert((link_health.onboard_control_sensors_present & motors) != 0);
    assert((link_health.onboard_control_sensors_health & motors) == 0);
    g_state.thrusters.link_ok = true;
    g_state.thrusters.pico_tlm_stamp_ms = host_millis;
    g_state.thrusters.pico_identity_stamp_ms = host_millis;
    g_state.thrusters.pico_identity.schema = TL_ID_SCHEMA;
    g_state.thrusters.pico_identity.protocol_rev = TL_PROTOCOL_REV;
    g_state.thrusters.esc_present = 0x7F;
    active_frame = frames::CLASS_ARATI7;
    g_params.dshot_bidir = 1;
    auto motor_health = [&]() {
        assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_ACCEPTED);
        mavlink_msg_sys_status_decode(&sent.back(), &link_health);
        return (link_health.onboard_control_sensors_health & motors) != 0;
    };
    assert(motor_health());
    g_state.thrusters.esc_status[0] = TL_ST_STARTING;
    assert(!motor_health());
    g_state.thrusters.esc_status[0] = 0;
    assert(motor_health());
    g_state.thrusters.esc_present = 0x3F;
    assert(!motor_health());
    g_state.thrusters.esc_present = 0x7F;
    g_state.thrusters.esc_fault = 0x80;
    assert(motor_health());
    g_state.thrusters.esc_fault = 1;
    assert(!motor_health());
    g_state.thrusters.esc_fault = 0;
    g_state.thrusters.pico_tlm_stamp_ms = host_millis - PICO_LINK_TIMEOUT_MS;
    assert(!motor_health());
    g_state.mtx_thrusters->fail_next = 1;
    assert(!motor_health());
    g_state.thrusters.pico_tlm_stamp_ms = host_millis;
    assert(motor_health());
    g_state.thrusters.esc_present = 0;
    g_params.dshot_bidir = 0;
    assert(motor_health());
    g_state.sensors.pm1_present = g_state.sensors.pm2_present = true;
    g_state.sensors.pm1_voltage = 12;
    g_state.sensors.pm2_voltage = 16;
    g_state.sensors.aux_valid = true;
    g_state.sensors.aux_stamp_ms = host_millis;
    assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_ACCEPTED);
    mavlink_msg_sys_status_decode(&sent.back(), &link_health);
    assert(link_health.voltage_battery == 16000 && link_health.current_battery == -1);
    g_state.sensors.pm2_present = false;
    assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_ACCEPTED);
    mavlink_msg_sys_status_decode(&sent.back(), &link_health);
    assert(link_health.voltage_battery == UINT16_MAX);
    for (float bad : {NAN, INFINITY, -1.0f, 70.0f}) {
        g_state.sensors.pm2_present = true;
        g_state.sensors.pm2_voltage = bad;
        assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_ACCEPTED);
        mavlink_msg_sys_status_decode(&sent.back(), &link_health);
        assert(link_health.voltage_battery == UINT16_MAX);
    }
    for (uint8_t id : {0, 1}) {
        mav_stream::sendBattery(id, id == 0 ? 12 : 16, id == 0 ? 1.5f : 0);
        mavlink_battery_status_t battery;
        mavlink_msg_battery_status_decode(&sent.back(), &battery);
        assert(battery.id == id && battery.voltages[0] == (id == 0 ? 12000 : 16000));
        assert(battery.battery_function == (id == 0 ? MAV_BATTERY_FUNCTION_AVIONICS
                                                   : MAV_BATTERY_FUNCTION_PROPULSION));
        assert(battery.current_battery == (id == 0 ? 150 : -1));
    }
    for (float bad : {NAN, INFINITY, -1.0f, 70.0f}) {
        mav_stream::sendBattery(0, bad, INFINITY);
        mavlink_battery_status_t battery;
        mavlink_msg_battery_status_decode(&sent.back(), &battery);
        assert(battery.voltages[0] == UINT16_MAX && battery.current_battery == -1);
    }
    g_state.sensors.pm2_voltage = 16;
    g_state.sensors.aux_stamp_ms = host_millis - ESPNOW_STALE_MS;
    assert(command(MAVLINK_MSG_ID_SYS_STATUS) == MAV_RESULT_ACCEPTED);
    mavlink_msg_sys_status_decode(&sent.back(), &link_health);
    assert(link_health.voltage_battery == UINT16_MAX);
    sent.clear();
    assert(command(MAVLINK_MSG_ID_AUTOPILOT_VERSION) == MAV_RESULT_ACCEPTED);
    mavlink_autopilot_version_t version;
    mavlink_msg_autopilot_version_decode(&sent.back(), &version);
    assert(version.os_sw_version == SROT_BUILD_ID_SCHEMA);
    assert(version.middleware_sw_version == SROT_FW_BEHAVIOUR_REV);
    assert(!memcmp(version.flight_custom_version, "HENGLA\0\0", 8));
    assert(!memcmp(version.middleware_custom_version, app_description.app_elf_sha256, 8));
    assert(!memcmp(version.os_custom_version, app_description.app_elf_sha256 + 8, 8));
    app_description.magic_word = 0;
    assert(command(MAVLINK_MSG_ID_AUTOPILOT_VERSION) == MAV_RESULT_ACCEPTED);
    mavlink_msg_autopilot_version_decode(&sent.back(), &version);
    assert(version.os_sw_version == 0);
    const uint8_t unknown[8] = {};
    assert(!memcmp(version.middleware_custom_version, unknown, 8));
    assert(!memcmp(version.os_custom_version, unknown, 8));
    app_description.magic_word = ESP_APP_DESC_MAGIC_WORD;
    memset(app_description.app_elf_sha256, 0, sizeof(app_description.app_elf_sha256));
    assert(command(MAVLINK_MSG_ID_AUTOPILOT_VERSION) == MAV_RESULT_ACCEPTED);
    mavlink_msg_autopilot_version_decode(&sent.back(), &version);
    assert(version.os_sw_version == 0);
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
    assert(imu.zacc == -1000 && imu.temperature == 0);
    sent.clear();
    snap.gx = NAN;
    assert(!mav_stream::sendAttitude(snap, 1) && !mav_stream::sendScaledImu(snap, 1));
    snap.gx = 1e30f;
    assert(!mav_stream::sendScaledImu(snap, 1));
    snap.gx = 0;
    assert(!mav_stream::sendVfrHud(snap) && !mav_stream::sendScaledPressure(snap, 1));
    snap.depth_ok = true;
    uint32_t t_hb = 0;
    const uint16_t iv_hb = 1000;
    auto beat = [&](uint32_t now) {
        using mav_stream::sendHeartbeat;
        const auto& s = snap;
#include "scheduled_heartbeat.inc"
    };
    snap.control_valid = false;
    beat(1000);
    snap.control_valid = true;
    snap.armed = true;
    accept_tx = false;
    beat(1010);
    assert(!t_hb && sent.empty());
    accept_tx = true;
    beat(1020);
    beat(1030);
    assert(t_hb == 1020 && sent.size() == 1);
    assert(mavlink_msg_heartbeat_get_base_mode(&sent.back()) & MAV_MODE_FLAG_SAFETY_ARMED);
    sent.clear();
    uint32_t last = UINT32_MAX-99;
    snap.pressure = 1012;
    snap.wtemp = 26;
    mav_stream::servicePressure(snap, 100, 0, last);
    mav_stream::servicePressure(snap, 99, 200, last);
    accept_tx = false;
    mav_stream::servicePressure(snap, 100, 200, last);
    accept_tx = true;
    snap.depth_ok = false;
    mav_stream::servicePressure(snap, 110, 200, last);
    assert(sent.empty() && last == UINT32_MAX-99);
    snap.depth_ok = true;
    snap.pressure = 1015;
    mav_stream::servicePressure(snap, 120, 200, last);
    assert(sent.size() == 1 && last == 100);
    mavlink_scaled_pressure2_t pressure;
    mavlink_msg_scaled_pressure2_decode(&sent.back(), &pressure);
    assert(pressure.time_boot_ms == 120 && pressure.press_abs == 1015);
    mav_stream::servicePressure(snap, 299, 200, last);
    mav_stream::servicePressure(snap, 5010, 200, last);
    mav_stream::servicePressure(snap, 5020, 200, last);
    assert(sent.size() == 2 && last == 5010);
    sent.clear();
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

    g_state.thrusters.link_ok = true;
    g_state.thrusters.pico_tlm_stamp_ms = host_millis;
    g_state.thrusters.esc_status[2] = TL_ST_WARNING;
    mav_stream::Snap health;
    mav_stream::snapshot(health);
    assert(health.esc_warning == 4);
    assert(!isfinite(health.rpm_direction));
    for (auto& status : g_state.thrusters.esc_status) status |= TL_ST_DIR_TRACKED;
    g_state.thrusters.esc_status[0] |= TL_ST_DIR_KNOWN;
    g_state.thrusters.rpm_stamp_ms[0] = host_millis;
    g_state.thrusters.esc_status[1] |= TL_ST_REVERSING;
    mav_stream::Snap direction;
    mav_stream::snapshot(direction);
    assert(direction.rpm_direction == 1 && direction.rpm_reversing == 2);
    g_state.mtx_thrusters->fail_next = 1;
    mav_stream::Snap busy;
    mav_stream::snapshot(busy);
    assert(!isfinite(busy.esc_warning));
    host_millis += PICO_LINK_TIMEOUT_MS;
    mav_stream::Snap expired;
    mav_stream::snapshot(expired);
    assert(!isfinite(expired.esc_warning));
    auto& mag = g_state.thrusters;
    mag.pico_tlm_stamp_ms = host_millis;
    mag.esc_present = 7;
    mag.rpm_magnitude_ms[0] = host_millis - 49;
    mag.rpm_magnitude_ms[1] = host_millis;
    mag.rpm_magnitude_ms[2] = host_millis - 50;
    mag.rpm_magnitude_ms[3] = host_millis; // not present
    mag.rpm_magnitude[0] = 700;
    mav_stream::Snap rpm_report;
    mav_stream::snapshot(rpm_report);
    assert(rpm_report.rpm_valid == 3 && rpm_report.rpm_magnitude[1] == 0);
    g_state.mtx_thrusters->fail_next = 1;
    mav_stream::Snap missed;
    mav_stream::snapshot(missed);
    assert(!missed.rpm_valid);
    rpm_report.rpm[0] = -700;
    sent.clear();
    mav_stream::sendEscStatus(rpm_report, host_millis);
    assert(sent.size() == 3);
    mavlink_named_value_float_t mask{};
    mavlink_msg_named_value_float_decode(&sent[2], &mask);
    assert(sent[2].msgid == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT && !strcmp(mask.name, "RPM_VALID"));
    assert(mask.value == 3 && mask.time_boot_ms == host_millis);
    mavlink_esc_telemetry_1_to_4_t magnitude;
    mavlink_msg_esc_telemetry_1_to_4_decode(&sent[0], &magnitude);
    assert(magnitude.rpm[0] == 700 && magnitude.rpm[1] == 0);
    assert(magnitude.count[2] == 1 && magnitude.count[3] == 0);
    sent.clear();
    rpm_report.rpm_direction = 0x0F;
    mav_stream::sendEscStatus(rpm_report, host_millis);
    assert(sent.size() == 4 && sent[0].msgid == MAVLINK_MSG_ID_ESC_STATUS);
    mavlink_esc_status_t signed_status;
    mavlink_msg_esc_status_decode(&sent[0], &signed_status);
    assert(signed_status.rpm[0] == -700);
    sent.clear();

    assert(command(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY) == MAV_RESULT_TEMPORARILY_REJECTED);
    auto& evidence = g_state.thrusters.rpm_evidence;
    evidence.schema = TL_RPM_SCHEMA;
    evidence.boot_us = 0x123456789ABCDEF0ULL;
    evidence.sample[0] = {1200,65535,1234,-1,TL_ST_RPM_VALID|TL_ST_DIR_TRACKED|TL_ST_DIR_KNOWN};
    evidence.sample[1].age_us = UINT32_MAX;
    g_state.thrusters.pico_tlm_stamp_ms = host_millis;
    g_state.thrusters.rpm_evidence_stamp_us = esp_timer_get_time();
    g_state.thrusters.rpm_evidence_epoch = 42;
    assert(command(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY) == MAV_RESULT_ACCEPTED);
    assert(sent.size() == 1);
    mavlink_debug_float_array_t raw;
    mavlink_msg_debug_float_array_decode(&sent.back(), &raw);
    assert(raw.array_id == SROT_RPM_EVIDENCE_ARRAY_ID && !strncmp(raw.name,"RPM_EVID",10));
    assert(raw.time_usec == (uint64_t)esp_timer_get_time());
    assert(raw.data[0] == 1 && raw.data[1] == 42);
    assert(raw.data[2] == 0xDEF0 && raw.data[3] == 0x9ABC && raw.data[4] == 0x5678 && raw.data[5] == 0x1234);
    assert(raw.data[6] == 1200 && raw.data[7] == 65535 && raw.data[8] == 1234 && raw.data[10] == -1);
    assert(raw.data[14] == 65535 && raw.data[15] == 65535);
    sent.clear();
    assert(command(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY) == MAV_RESULT_ACCEPTED);
    mavlink_msg_debug_float_array_decode(&sent.back(), &raw);
    assert(raw.time_usec == g_state.thrusters.rpm_evidence_stamp_us && raw.data[7] == 65535);
    sent.clear();
    g_state.mtx_thrusters->fail_next = 1;
    assert(command(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY) == MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.thrusters.rpm_evidence_stamp_us -= PICO_LINK_TIMEOUT_MS * 1000;
    assert(command(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY) == MAV_RESULT_TEMPORARILY_REJECTED);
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
    // Disabled channels supply no direction status. They cannot suppress active RPM banks.
    for (int frame : {0, 1, 3, 4}) {
        active_frame = frame;
        host_millis = 5000;
        const uint8_t active = mixer::activeOutputMask();
        auto& thr = g_state.thrusters;
        thr.link_ok = true;
        thr.pico_tlm_stamp_ms = thr.pico_identity_stamp_ms = host_millis;
        thr.pico_identity.schema = TL_ID_SCHEMA;
        thr.pico_identity.protocol_rev = TL_PROTOCOL_REV;
        for (int i = 0; i < NUM_THRUSTERS; ++i) {
            thr.esc_status[i] = active & (1u << i) ? TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN | TL_ST_RPM_VALID : 0;
            thr.rpm_stamp_ms[i] = host_millis;
            thr.rpm[i] = (i % 2 ? -100 : 100) * (i + 1);
        }
        mav_stream::Snap snap;
        mav_stream::snapshot(snap);
        assert(snap.rpm_direction == active && snap.rpm_reversing == 0);
        sent.clear();
        mav_stream::sendEscStatus(snap, host_millis);
        unsigned banks = 0;
        for (const auto& message : sent) {
            if (message.msgid != MAVLINK_MSG_ID_ESC_STATUS) continue;
            ++banks;
            mavlink_esc_status_t esc;
            mavlink_msg_esc_status_decode(&message, &esc);
            for (int i = 0; i < 4; ++i) {
                const int motor = esc.index + i;
                assert(esc.rpm[i] == (active & (1u << motor) ? thr.rpm[motor] : 0));
            }
        }
        assert(banks == 2);
        thr.rpm_stamp_ms[4] = host_millis - 50;
        snap = {};
        mav_stream::snapshot(snap);
        sent.clear();
        mav_stream::sendEscStatus(snap, host_millis);
        banks = 0;
        for (const auto& message : sent) if (message.msgid == MAVLINK_MSG_ID_ESC_STATUS) ++banks;
        assert(banks == 1); // A stale active motor still withdraws its signed bank.
    }
    puts("one-shot messages, health/TX admission, TIMESYNC and active-frame signed RPM banks PASS");
}
