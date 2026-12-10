#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "control/inertial_attitude.h"
#include "drivers/bno085.h"
#include "drivers/icm42605.h"

SystemState g_state;

namespace bno085 {
static bool current = true;
bool attitudeValid() { return current; }
uint32_t resetCount() { return 0; }
}

namespace icm42605 {
uint32_t missed() { return 0; }
uint32_t received() { return 200; }
uint32_t ioErrors() { return 0; }
}

static void publishBno(const bno085::Sample& imu, bool imu_new = true) {
    const float gx = imu.gyro_x, gy = imu.gyro_y, gz = imu.gyro_z;
    const float level_r = 0, level_p = 0, yaw_abs_off = 0;
    const uint32_t bnoMaxUs = 0, baroMaxUs = 0;
#include "icm_reference.inc"
    SensorState& s = g_state.sensors;
#include "imu_publish.inc"
}

static void publishIcm(const icm42605::Sample& icm, const inertial::Attitude& estimate) {
    static bool previousFullyReady = false;
    static uint32_t controlLosses = 0;
#include "icm_worker_health.inc"
    const auto angles = estimate.attitude().euler();
    const uint32_t taskMaxUs = 1000;
    SensorState& s = g_state.sensors;
#include "icm_worker_publish.inc"
}

int main() {
    g_state.initMutexes();
    auto& s = g_state.sensors;
    inertial::Attitude estimate;
    icm42605::Sample icm;
    icm.accel.z = -inertial::Attitude::gravity;
    bno085::Sample bno;
    bno.acc_accuracy = 3;
    host_millis = 1000;
    bno.attitude_receipt_us = micros();
    bno.attitude_stamp_ms = millis();
    publishBno(bno);
    assert(s.bno_valid && s.icm_reference.stamp_us == micros());
    assert(!s.imuFresh(millis()) && !s.icm_stamp_us);

    for (unsigned i = 0; i < 200; ++i) {
        host_millis += 5;
        bno.attitude_receipt_us = micros();
        bno.attitude_stamp_ms = millis();
        publishBno(bno);
        icm.stamp_us = micros();
        estimate.advance(icm.stamp_us, icm.gyro, icm.accel, s.icm_reference.stamp_us,
                         s.icm_reference.attitude, true, true);
    }
    publishIcm(icm, estimate);
    assert(s.imuFresh(millis()) && !s.icm_holdover && s.imu_linear_stamp_ms);
    assert(s.icm_control_losses == 0);
    const auto bnoStamp = s.bno_attitude_stamp_ms;
    const auto controllerGeneration = s.imu_generation;

    // A long BNO task pause leaves the ICM publishing from its own samples.
    for (unsigned i = 0; i < 340; ++i) {
        host_millis += 5;
        icm.stamp_us = micros();
        assert(estimate.advance(icm.stamp_us, icm.gyro, icm.accel, s.icm_reference.stamp_us,
                                s.icm_reference.attitude, false, false));
        publishIcm(icm, estimate);
        assert(s.imuFresh(millis()) && s.bno_attitude_stamp_ms == bnoStamp);
    }
    assert(s.icm_holdover && !s.imu_linear_stamp_ms);
    assert(s.icm_control_losses == 1);
    assert(s.imu_generation == controllerGeneration);

    // A new BNO report can't extend the ICM's deadline during a worker pause.
    host_millis += ICM_GYRO_FRESHNESS_US / 1000;
    bno.attitude_receipt_us = micros();
    bno.attitude_stamp_ms = millis();
    publishBno(bno);
    assert(s.bno_attitude_stamp_ms == millis() && s.icm_reference.stamp_us == micros());
    assert(s.control_gyro_stamp_us == icm.stamp_us && s.icm_stamp_us == icm.stamp_us);
    assert(!s.imuFresh(millis()) && !s.imu_linear_stamp_ms);

    bno085::current = false;
    publishBno(bno, false);
    assert(!s.bno_valid && !s.icm_reference.stamp_us);
    publishIcm(icm, estimate);
    assert(!s.imu_valid && !s.control_gyro_stamp_us && s.icm_stamp_us == icm.stamp_us);
    assert(s.icm_control_losses == 1); // a holdover and expiry count as one continuous loss
    puts("ICM/BNO publication isolation, holdover and expiry PASS");
}
