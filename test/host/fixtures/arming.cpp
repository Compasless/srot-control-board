#include <cassert>
#include <cstdio>
#include <cstring>
#include "state_types.h"
#include "comms/params.h"
#include "control/arming.h"
#include "control/frames.h"

SystemState g_state;
Params g_params{};
static int active_frame = frames::CLASS_LEGACY_VECTORED8;
namespace mixer { int activeFrameClass() { return active_frame; } }

// A board reset to defaults must come up as the hull its image is built for (#48).
constexpr bool defaultDirections(std::initializer_list<int> want) {
    int i = 0;
    for (int d : want) if (DEF_MOT_DIR[i++] != d) return false;
    return i == 8;
}
#ifdef SROT_ICM_ARATI_MOUNT
static_assert(DEF_FRAME_CLASS == 4 && DEF_FRAME_REVERSE == 0);
static_assert(defaultDirections({-1, 1, 1, -1, 1, 1, 1, 1}));
#else
static_assert(DEF_FRAME_CLASS == 0 && defaultDirections({-1, 1, 1, 1, 1, 1, 1, -1}));
#endif

int main() {
    g_state.initMutexes();
    host_millis = 1000;
    g_params.arming_check = 1;
    g_state.control.mode = FlightMode::MANUAL;
    g_state.sensors.imu_valid = true;
    g_state.sensors.imu_attitude_stamp_ms = g_state.sensors.imu_gyro_stamp_ms = host_millis;
    g_state.thrusters.link_ok = true;
    g_state.thrusters.pico_tlm_stamp_ms = host_millis;
    g_state.thrusters.pico_identity_stamp_ms = host_millis;
    g_state.thrusters.pico_identity.schema = TL_ID_SCHEMA;
    g_state.thrusters.pico_identity.protocol_rev = TL_PROTOCOL_REV;
    g_state.thrusters.esc_present = 0xFF;
    const char* reason = nullptr;
#if defined(SROT_ICM_OUTPUT_ISOLATED) || (defined(SROT_ICM42605) && !defined(SROT_ICM_CONTROL))
    g_state.sensors.aux_valid = true;
    g_state.sensors.aux_stamp_ms = host_millis;
#ifdef SROT_ICM_OUTPUT_ISOLATED
    g_state.sensors.control_gyro_stamp_us = micros();
    const char* refusal = "ICM controller validation is disarmed only";
#else
    const char* refusal = "ICM logging profile is disarmed only";
#endif
    for (float checks : {0.0f, 1.0f}) {
        g_params.arming_check = checks;
        assert(!arming::canArm(&reason));
        assert(!strcmp(reason, refusal));
    }
    return 0;
#endif
#ifdef SROT_ICM_ARATI_MOUNT
    for (float checks : {0.0f, 1.0f}) {
        g_params.arming_check = checks;
        assert(!arming::canArm(&reason) && !strcmp(reason, "ICM Arati profile requires active frame 4"));
    }
    active_frame = frames::CLASS_ARATI;
    g_params.arming_check = 1;
#endif
#ifdef SROT_ICM_CONTROL
    g_params.arming_check = 0;
    assert(!arming::canArm(&reason) && !strcmp(reason, "ICM attitude unavailable"));
    g_state.sensors.control_gyro_stamp_us = micros()-20000;
    assert(!arming::canArm(&reason) && !strcmp(reason, "ICM attitude unavailable"));
    g_state.sensors.control_gyro_stamp_us = micros();
    g_state.sensors.icm_holdover = true;
    for (float checks : {0.0f, 1.0f}) {
        g_params.arming_check = checks;
        assert(!arming::canArm(&reason) && !strcmp(reason, "BNO tilt reference stale"));
    }
    g_state.sensors.icm_holdover = false;
    g_params.arming_check = 0;
    g_state.mtx_sensors->fail_next = 1;
    assert(!arming::canArm(&reason) && !strcmp(reason, "state busy"));
    g_params.arming_check = 1;
#endif
    assert(!arming::canArm(&reason));
    assert(!strcmp(reason, "thruster power state unknown"));

    g_state.sensors.aux_valid = true;
    g_state.sensors.aux_stamp_ms = host_millis;
    assert(arming::canArm(&reason));
    g_state.sensors.aux_voltage = 0;  // Invalid voltage still carries a physical kill state.
    g_state.sensors.kill_switch = true;
    assert(!arming::canArm(&reason));
    assert(!strcmp(reason, "thruster power cut"));

    g_state.sensors.kill_switch = false;
    assert(arming::canArm(&reason));
    g_state.sensors.kill_switch = true;
    g_state.sensors.aux_stamp_ms = host_millis - ESPNOW_STALE_MS;
    assert(!arming::canArm(&reason) && !strcmp(reason, "thruster power state unknown"));
    g_state.sensors.aux_stamp_ms = host_millis;
    g_state.sensors.aux_valid = false;
    assert(!arming::canArm(&reason) && !strcmp(reason, "thruster power state unknown"));
    g_state.sensors.aux_valid = true;
    g_state.sensors.aux_stamp_ms = 0;
    assert(!arming::canArm(&reason) && !strcmp(reason, "thruster power state unknown"));

    g_state.sensors.aux_stamp_ms = host_millis;
    g_state.mtx_sensors->fail_next = 1;
    assert(!arming::canArm(&reason) && !strcmp(reason, "state busy"));
    g_params.arming_check = 0;
    g_state.sensors.aux_valid = false;
    g_state.sensors.kill_switch = false;
    assert(arming::canArm(&reason));
    g_state.sensors.aux_valid = true;
    g_state.sensors.aux_stamp_ms = host_millis;
    g_state.sensors.kill_switch = true;
    assert(!arming::canArm(&reason) && !strcmp(reason, "thruster power cut"));
    g_state.sensors.kill_switch = false;
    assert(arming::canArm(&reason));
    g_state.control.mode = FlightMode::STUNT;
    assert(!arming::canArm(&reason));
    g_state.control.mode = FlightMode::MANUAL;
#if THRUSTER_BACKEND == THRUSTER_PICO
    for (float checks : {0.0f, 1.0f}) {
        g_params.arming_check = checks;
        g_state.thrusters.link_ok = false;
        assert(!arming::canArm(&reason) && !strcmp(reason, "thruster link down"));
        g_state.thrusters.link_ok = true;
        g_state.thrusters.pico_tlm_stamp_ms = host_millis - PICO_LINK_TIMEOUT_MS;
        assert(!arming::canArm(&reason) && !strcmp(reason, "thruster link down"));
        g_state.thrusters.pico_tlm_stamp_ms = 0;
        assert(!arming::canArm(&reason));
        g_state.thrusters.pico_tlm_stamp_ms = host_millis;
        g_state.mtx_thrusters->fail_next = 1;
        assert(!arming::canArm(&reason) && !strcmp(reason, "thruster state busy"));
    }
    g_params.arming_check = 1;
    g_params.dshot_bidir = 1;
    g_state.thrusters.pico_identity.protocol_rev = 1;
    assert(!arming::canArm(&reason) && !strcmp(reason, "Pico firmware update needed"));
    g_state.thrusters.pico_identity.protocol_rev = TL_PROTOCOL_REV;
    g_state.thrusters.pico_identity_stamp_ms = host_millis - TL_ID_TIMEOUT_MS;
    assert(!arming::canArm(&reason));
    g_state.thrusters.pico_identity_stamp_ms = host_millis;
    for (int frame : {frames::CLASS_LEGACY_VECTORED8, frames::CLASS_ARATI5, frames::CLASS_ARATI7, frames::CLASS_ARATI}) {
#ifdef SROT_ICM_ARATI_MOUNT
        if (frame != frames::CLASS_ARATI) continue;
#endif
        active_frame = frame;
        g_state.thrusters.esc_fault = 0;
        const auto* geometry = frames::get(frame);
        const int count = geometry ? geometry->n : NUM_THRUSTERS;
        const uint8_t expected = (uint8_t)((1u << count) - 1u);
        g_state.thrusters.esc_present = expected;
        assert(arming::canArm(&reason));
        g_state.thrusters.esc_status[0] = TL_ST_STARTING;
        assert(!arming::canArm(&reason) && !strcmp(reason, "ESC neutral startup"));
        g_params.arming_check = 0;
        g_state.mtx_sensors->fail_next = 1;
        assert(!arming::canArm(&reason));
        assert(g_state.mtx_sensors->fail_next == 1);
        g_state.mtx_sensors->fail_next = 0;
        g_params.arming_check = 1;
        g_state.thrusters.esc_status[0] = 0;
        g_state.thrusters.esc_present &= ~1u;
        assert(!arming::canArm(&reason) && !strcmp(reason, "expected ESC absent"));
        g_params.arming_check = 0;
        assert(arming::canArm(&reason));
        g_params.arming_check = 1;
        g_state.thrusters.esc_present = expected;
        g_state.thrusters.esc_fault = 1;
        assert(!arming::canArm(&reason) && !strcmp(reason, "thruster stall fault"));
        g_params.arming_check = 0;
        assert(!arming::canArm(&reason) && !strcmp(reason, "thruster stall fault"));
        g_params.arming_check = 1;
        g_state.thrusters.esc_fault = (uint8_t)~expected;
        assert(arming::canArm(&reason));
    }
    g_state.thrusters.esc_fault = 0;
    g_state.thrusters.esc_present = 0;
    g_params.dshot_bidir = 0;
    assert(arming::canArm(&reason)); // unidirectional DShot cannot prove ESC presence
#else
    g_params.arming_check = 1;
    g_params.dshot_bidir = 1;
    g_state.thrusters = ThrusterState{};
    assert(arming::canArm(&reason)); // the RMT backend has no Pico telemetry path
#endif
    g_state.mtx_cal->fail_next = 1;
    assert(!arming::canArm(&reason) && !strcmp(reason, "calibration state busy"));
    puts("arming: fresh Hall kill refuses with invalid voltage, clear/stale/unknown states, mutex miss and bench/mode gates PASS");
}
