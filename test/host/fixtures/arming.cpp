#include <cassert>
#include <cstdio>
#include <cstring>
#include "state_types.h"
#include "comms/params.h"
#include "control/arming.h"

SystemState g_state;
Params g_params{};

int main() {
    g_state.initMutexes();
    host_millis = 1000;
    g_params.arming_check = 1;
    g_state.control.mode = FlightMode::MANUAL;
    g_state.sensors.imu_valid = true;
    g_state.sensors.imu_attitude_stamp_ms = g_state.sensors.imu_gyro_stamp_ms = host_millis;
    const char* reason = nullptr;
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
    puts("arming: fresh Hall kill refuses with invalid voltage, clear/stale/unknown states, mutex miss and bench/mode gates PASS");
}
