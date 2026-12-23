#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "drivers/bno085.h"
#include "control/body_frame.h"
namespace bno085 {
#include "attitude_decode.inc"
enum { SH2_GAME_ROTATION_VECTOR, SH2_LINEAR_ACCELERATION, SH2_GRAVITY,
       SH2_GYROSCOPE_CALIBRATED, SH2_MAGNETIC_FIELD_CALIBRATED };
struct Vector { float x = 0, y = 0, z = 0; };
struct Event {
    int sensorId = 0;
    uint8_t sequence = 0;
    uint8_t status = 3;
    struct {
        struct { float real = 1, i = 0, j = 0, k = 0; } gameRotationVector;
        Vector linearAcceleration, gravity, gyroscope, magneticField;
    } un;
};
using sh2_SensorEvent_t = Event;
using sh2_SensorValue_t = Event;
static constexpr int SH2_OK = 0;
static int sh2_decodeSensorEvent(Event* value, Event* event) {
    *value = *event;
    return SH2_OK;
}
static Event s_val;
static Sample* s_poll_sample = nullptr;
static bool s_poll_updated = false;
static bool s_attitude_current = false;
static uint32_t s_session_start_ms = 0, s_recovery_until = 0;
static uint32_t s_last_attitude_ms = 0, s_last_event_ms = 0;
bool attitudeValid() { return s_attitude_current; }
uint32_t resetCount() { return 0; }
#include "imu_events.inc"
static void event(Sample& out, int family, bool in_recovery = false) {
    s_val.sensorId = family;
    s_recovery_until = in_recovery ? millis() + 1 : 0;
    s_poll_sample = &out;
    handleReport(nullptr, &s_val);
    s_poll_sample = nullptr;
}
static void reset(Sample& out) {
#include "imu_reset.inc"
}
}

static SensorState sensors;
static void publish(const bno085::Sample& imu, bool imu_new = true) {
    SensorState& s = sensors;
    const float gx = imu.gyro_x, gy = imu.gyro_y, gz = imu.gyro_z;
    const float level_r = 0, level_p = 0, yaw_abs_off = 0;
#include "imu_publish.inc"
}
int main() {
    using namespace bno085;
    Sample imu;
    host_millis = 1000;
    event(imu, SH2_GAME_ROTATION_VECTOR);
    publish(imu);
    assert(!sensors.imuFresh(millis()));
    host_millis = 1010;
    event(imu, SH2_GYROSCOPE_CALIBRATED);
    publish(imu);
    assert(sensors.imuFresh(millis()));
    const auto gyro_stamp = imu.gyro_stamp_ms;
    for (host_millis = 1020; host_millis <= 1520; host_millis += 10) {
        event(imu, SH2_GAME_ROTATION_VECTOR);
        event(imu, SH2_GRAVITY);
        event(imu, SH2_MAGNETIC_FIELD_CALIBRATED);
        event(imu, SH2_LINEAR_ACCELERATION);
        publish(imu);
        assert(imu.gyro_stamp_ms == gyro_stamp);
        assert(sensors.imuFresh(millis()) == (millis() - gyro_stamp < IMU_STALE_MS));
    }
    assert(sensors.imu_stamp_ms == imu.attitude_stamp_ms);
    host_millis = 1600;
    event(imu, SH2_GYROSCOPE_CALIBRATED);
    publish(imu);
    assert(sensors.imuFresh(millis()));
    const auto attitude_stamp = imu.attitude_stamp_ms;
    host_millis = attitude_stamp + IMU_STALE_MS;
    event(imu, SH2_GYROSCOPE_CALIBRATED);
    publish(imu);
    assert(!sensors.imuFresh(millis()));
    assert(imu.attitude_stamp_ms == attitude_stamp);

    reset(imu);
    publish(imu, false); // reset invalidation is published without an accepted sample
    assert(imu.generation == 1 && sensors.imu_generation == 1);
    assert(!sensors.imu_attitude_stamp_ms && !sensors.imu_gyro_stamp_ms);
    assert(!sensors.imu_linear_stamp_ms && !sensors.imu_gravity_stamp_ms && !sensors.imu_mag_stamp_ms);
    event(imu, SH2_GAME_ROTATION_VECTOR, true);
    event(imu, SH2_GYROSCOPE_CALIBRATED, true);
    publish(imu);
    assert(!sensors.imuFresh(millis()));
    event(imu, SH2_GAME_ROTATION_VECTOR);
    publish(imu);
    assert(!sensors.imuFresh(millis()));
    event(imu, SH2_GYROSCOPE_CALIBRATED);
    publish(imu);
    assert(sensors.imuFresh(millis()));
    const auto valid_gyro = imu.gyro_stamp_ms;
    host_millis += 10;
    s_val.un.gyroscope.x = NAN;
    event(imu, SH2_GYROSCOPE_CALIBRATED);
    assert(imu.gyro_stamp_ms == valid_gyro);
    s_val.un.gyroscope.x = 0;

    struct { bool imu_ok; uint32_t imu_attitude_stamp_ms, imu_gyro_stamp_ms; } in {
        true, sensors.imu_attitude_stamp_ms, sensors.imu_gyro_stamp_ms
    };
    host_millis += IMU_STALE_MS;
#include "imu_control_gate.inc"
    assert(!in.imu_ok); // an old local copy cannot refresh validity during a lock miss

    host_millis = UINT32_MAX - 100;
    event(imu, SH2_GAME_ROTATION_VECTOR);
    event(imu, SH2_GYROSCOPE_CALIBRATED);
    publish(imu);
    host_millis += IMU_STALE_MS - 1;
    assert(sensors.imuFresh(millis()));
    ++host_millis;
    assert(!sensors.imuFresh(millis()));
    imu.generation = UINT32_MAX;
    reset(imu);
    assert(imu.generation == 1);
    {   // SH-2 sequence gaps: reports the BNO numbered and the host never read.
        const uint32_t before = s_lost_reports;
        s_sequence_known[0] = s_sequence_known[1] = false;
        countSequence(0, 250); countSequence(0, 251);
        assert(s_lost_reports == before);
        countSequence(0, 254);                       // 252 and 253 lost
        assert(s_lost_reports == before + 2);
        countSequence(0, 1);                         // wraps: 255 and 0 lost
        assert(s_lost_reports == before + 4);
        countSequence(1, 9); countSequence(1, 10);   // gyro numbered on its own
        assert(s_lost_reports == before + 4);
        s_sequence_known[0] = false;                 // after a reset the first report starts over
        countSequence(0, 77);
        assert(s_lost_reports == before + 4);
    }
    puts("IMU family isolation, retained receipt stamps, reset invalidation, malformed rates and wrap PASS");
}
