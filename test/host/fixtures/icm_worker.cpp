#include <cassert>
#include <cstdio>
#include <vector>
#include "control/rpm_notch.h"

#define SROT_ICM_NOTCH_SOURCES {5, 1}
#define SROT_ICM_VIBRATION_LOG
#include "state_types.h"
#include "control/icm_control_sample.h"
#include "control/inertial_attitude.h"
#include "drivers/bno085.h"
#include "drivers/icm42605.h"

using inertial::ArmState;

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

namespace yaw_ref { float offset() { return 0; } }
namespace nav_timing {
static int misses = 0;
void referenceLockMiss() { ++misses; }
}
static void publishBno(const bno085::Sample& imu, bool imu_new = true) {
    const float gx = imu.gyro_x, gy = imu.gyro_y, gz = imu.gyro_z;
    const float level_r = 0, level_p = 0, yaw_abs_off = 0;
    const uint32_t bnoMaxUs = 0, baroMaxUs = 0;
#include "icm_reference.inc"
    SensorState& s = g_state.sensors;
#include "imu_publish.inc"
}

static void publishIcm(const icm42605::Sample& icm, const inertial::Attitude& estimate,
                       bool mirrorToTelemetry = true) {
    static icm_control_sample::Sample controlSample;
    static bool previousFullyReady = false;
    static uint32_t controlLosses = 0, attitudeLosses = 0;
    static bool previousEstimateFresh = false;
#include "icm_worker_health.inc"
    const auto angles = estimate.attitude().euler();
    const bool holdover = estimateFresh && !referenceFresh;
#include "icm_control_sample.inc"
    if (!mirrorToTelemetry) return;
    const uint32_t taskMaxUs = 1000, armLockMisses = 0;
    SensorState& s = g_state.sensors;
#include "icm_worker_publish.inc"
}

static constexpr attitude::NotchSource kNotchSources[]{SROT_ICM_NOTCH_SOURCES};
static constexpr size_t kNotchCount = 1;
static uint64_t esp_timer_get_time() { return uint64_t(millis()) * 1000; }

namespace attitude {
static uint32_t measurementStamp = 0;
static unsigned measurementUpdates = 0;
static unsigned measurementResets = 0;
static std::vector<icm_control_sample::RateSample> measurementHistory;
void setMeasurement(rotation::Quaternion, uint32_t stamp, const rotation::Vector*,
                    const icm_control_sample::RateSample* earlier, unsigned count) {
    measurementStamp = stamp;
    measurementHistory.assign(earlier, earlier + count);
    ++measurementUpdates;
}
void resetRateMeasurement() { ++measurementResets; }
}

namespace sd_log {
struct FilterEntry { uint32_t stamp; uint8_t status; };
static std::vector<FilterEntry> log;
void queueIcmFilter(uint32_t stamp, rotation::Vector before, rotation::Vector after,
                    uint8_t, bool, uint8_t status) {
    if (!status) assert(before.x == after.x && before.y == after.y && before.z == after.z);
    if (stamp) log.push_back({stamp, status});
}
}

static void applyHistory(const icm_control_sample::Input& icm, uint16_t epoch,
                         bool rpmFresh = true, bool armed = true) {
    const auto& imu = icm.sample;
    struct {
        float gx, gy, gz;
        bool armed = true, imu_ok = true, autotune = false;
        uint32_t control_gyro_stamp_us;
        rotation::Quaternion attitude;
        FlightMode mode = FlightMode::STABILIZE;
        uint16_t rpm_evidence_epoch;
        uint32_t rpm_output_stamp_ms;
        uint64_t rpm_receipt_us;
        tl_rpm_sample_t notch_rpm[1]{};
    } in{};
    in.gx = imu.rates.x;
    in.gy = imu.rates.y;
    in.gz = imu.rates.z;
    in.armed = armed;
    in.attitude = imu.attitude;
    in.control_gyro_stamp_us = imu.stamp_us;
    in.rpm_evidence_epoch = epoch;
    in.rpm_output_stamp_ms = millis();
    in.rpm_receipt_us = rpmFresh ? esp_timer_get_time()-1000 : 0;
    in.notch_rpm[0].magnitude = 2400;
    in.notch_rpm[0].flags = TL_ST_RPM_VALID;
#include "icm_rate_history.inc"
}

static void verifyRateReplay() {
    using namespace icm_control_sample;
    host_millis = 3000;
    Sample sample;
    sample.stamp_us = micros()-10000;
    publish(sample);
    sd_log::log.clear();
    applyHistory(take(), 1); // First sample seeds history with no filtering.
    assert(sd_log::log.size() == 1 && sd_log::log[0].status == 0);
    const auto oldest = micros()-5000;
    sample.stamp_us = oldest;
    publish(sample);
    sample.stamp_us = micros();
    publish(sample);
    sd_log::log.clear();
    attitude::measurementUpdates = 0;
    applyHistory(take(), 1);
    assert(sd_log::log.size() == 2 && attitude::measurementUpdates == 1);
    assert(sd_log::log[0].stamp == oldest && sd_log::log[0].status == 1);
    assert(sd_log::log[1].stamp == micros() && sd_log::log[1].status == 1);
    assert(attitude::measurementStamp == micros());
    assert(attitude::measurementHistory.size() == 1);
    assert(attitude::measurementHistory[0].stamp_us == oldest);

    host_millis += 10;
    sample.stamp_us = micros()-5000;
    publish(sample);
    sample.stamp_us = micros();
    publish(sample);
    sd_log::log.clear();
    const unsigned previousResets = attitude::measurementResets;
    applyHistory(take(), 2); // New Pico epoch bypasses replay and reseeds.
    assert(sd_log::log.size() == 2 && sd_log::log[0].status == 0 && sd_log::log[1].status == 0);
    assert(attitude::measurementResets == previousResets + 1 && attitude::measurementHistory.empty());

    host_millis += 30;
    sample.stamp_us = micros()-25000;
    publish(sample);
    sample.stamp_us = micros();
    publish(sample);
    sd_log::log.clear();
    applyHistory(take(), 2);
    assert(sd_log::log.size() == 1 && sd_log::log[0].stamp == micros());
    assert(attitude::measurementHistory.empty()); // Held edges outlive neither gyro nor filter freshness.

    auto nextEdge = [&](bool rpmFresh) {
        host_millis += 5;
        sample.stamp_us = micros();
        publish(sample);
        applyHistory(take(), 2, rpmFresh);
        return sd_log::log.back().status;
    };
    for (unsigned i = 0; i < 30; ++i) nextEdge(true);
    assert(sd_log::log.back().status == 0x11); // Active and tracking.
    assert(nextEdge(false) == 1); // Filter fades but is no longer tracking fresh RPM.
    for (unsigned i = 0; i < 30; ++i) nextEdge(false);
    assert(sd_log::log.back().status == 0); // Armed but without usable RPM.
    assert(nextEdge(true) == 1);

    host_millis += 5;
    sample.stamp_us = micros();
    publish(sample);
    applyHistory(take(), 2, true, false); // Enter bypass.
    host_millis += 10;
    sample.stamp_us = micros()-5000;
    sample.rates = {.2f,-.1f,.05f};
    publish(sample);
    sample.stamp_us = micros();
    publish(sample);
    applyHistory(take(), 2, true, false);
    assert(attitude::measurementHistory.size() == 1);
    assert(attitude::measurementHistory[0].rates.x == .2f);
}

// The ICM worker reads the arm state the control task published, never the lock.
static void verifyArmedMirror() {
    using icm_control_sample::armed;
    constexpr uint32_t age = icm_control_sample::armedMaxAgeUs;
    assert(armed(1000000, age) == ArmState::Unknown);          // never published
    icm_control_sample::publishArmed(false, 1000000);
    assert(armed(1000000, age) == ArmState::Disarmed);
    assert(armed(1000000 + age, age) == ArmState::Disarmed);
    assert(armed(1000000 + age + 2, age) == ArmState::Unknown); // the control task stalled
    assert(armed(999000, age) == ArmState::Disarmed);           // published after now was read
    icm_control_sample::publishArmed(true, 2000001);            // an odd stamp keeps its arm bit
    assert(armed(2000004, age) == ArmState::Armed);
    icm_control_sample::publishArmed(true, 0xFFFFF000u);        // across the micros() wrap
    assert(armed(0x00000800u, age) == ArmState::Armed);
    icm_control_sample::publishArmed(false, 0);                 // stamp 0 is still a publication
    assert(armed(5, age) == ArmState::Disarmed);
    // Propulsion quiet: true only when published quiet and still fresh.
    using icm_control_sample::quiet;
    assert(!quiet(1000, 50));                                   // never published
    icm_control_sample::publishQuiet(true, 1000);
    assert(quiet(1000, 50) && quiet(1049, 50) && !quiet(1050, 50));
    icm_control_sample::publishQuiet(false, 1100);
    assert(!quiet(1100, 50));
    icm_control_sample::publishQuiet(true, 1101);              // an odd stamp keeps its flag
    assert(quiet(1102, 50));
}

int main() {
    verifyArmedMirror();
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
    g_state.mtx_sensors->fail_next = 1;
    publishBno(bno);
    assert(!s.icm_reference.stamp_us && nav_timing::misses == 1);
    publishBno(bno, false);
    assert(s.bno_valid && s.icm_reference.stamp_us == micros());
    assert(!s.imuFresh(millis()) && !s.icm_stamp_us);

    for (unsigned i = 0; i < 200; ++i) {
        host_millis += 5;
        bno.attitude_receipt_us = micros();
        bno.attitude_stamp_ms = millis();
        publishBno(bno);
        icm.stamp_us = micros();
        estimate.advance(icm.stamp_us, icm.gyro, icm.accel, s.icm_reference.stamp_us,
                         s.icm_reference.attitude, ArmState::Disarmed, true);
    }
    {
        auto test = estimate;
        inertial::ReferenceCheck check;
        auto checkRef = [&](uint32_t elapsed, uint32_t age, float rate) {
            uint32_t t = icm.stamp_us + elapsed;
            test.advance(t, {rate,0,0}, icm.accel, t-age, {}, ArmState::Armed, false, &check);
            return check.result;
        };
        for (uint32_t i=1; i<=9; ++i) checkRef(i*5000, i*5000, 0);
        assert(checkRef(50000, 40000, 0) == inertial::ReferenceCheck::Old);
        assert(checkRef(55000, 45000, 0) == inertial::ReferenceCheck::None);
        assert(checkRef(60000, 3000, .6f) == inertial::ReferenceCheck::Rate);
        assert(checkRef(65000, 1000, 0) == inertial::ReferenceCheck::Accepted);
        assert(check.ageUs == 1000);
    }
    publishIcm(icm, estimate);
    assert(s.imuFresh(millis()) && !s.icm_holdover && s.imu_linear_stamp_ms);
    assert(s.icm_control_losses == 0);
    const auto firstInput = icm_control_sample::take();
    const auto& first = firstInput.sample;
    assert(firstInput.count == 1 && firstInput.history[0].stamp_us == first.stamp_us);
    publishIcm(icm, estimate, false);
    assert(icm_control_sample::take().count == 0);
    assert(first.stamp_us == s.control_gyro_stamp_us);
    assert(first.stamp_ms == s.imu_gyro_stamp_ms && first.ever_valid && !first.holdover);
    assert(first.attitude.w == s.quat_w && first.linear.z == s.lin_accel.z);

    // A contended telemetry publication must neither delay the new sample
    // nor mix its quaternion and rates with telemetry from the prior edge.
    host_millis += 5;
    icm.stamp_us = micros();
    assert(estimate.advance(icm.stamp_us, {0, .25f, 0}, icm.accel,
                            s.icm_reference.stamp_us, s.icm_reference.attitude, ArmState::Armed, false));
    publishIcm(icm, estimate, false);
    const auto secondInput = icm_control_sample::take();
    const auto& second = secondInput.sample;
    assert(secondInput.count == 1 && secondInput.history[0].rates.y == second.rates.y);
    assert(s.control_gyro_stamp_us == first.stamp_us && s.gyro.y == first.rates.y);
    assert(second.stamp_us == icm.stamp_us && second.rates.y == estimate.rate().y);
    assert(second.attitude.v.y == estimate.attitude().v.y && second.angles.y != first.angles.y);

    const auto bnoStamp = s.bno_attitude_stamp_ms;
    const auto controllerGeneration = s.imu_generation;

    // A long BNO task pause leaves the ICM publishing from its own samples.
    for (unsigned i = 0; i < 340; ++i) {
        host_millis += 5;
        icm.stamp_us = micros();
        assert(estimate.advance(icm.stamp_us, icm.gyro, icm.accel, s.icm_reference.stamp_us,
                                s.icm_reference.attitude, ArmState::Armed, false));
        publishIcm(icm, estimate);
        assert(s.imuFresh(millis()) && s.bno_attitude_stamp_ms == bnoStamp);
    }
    assert(s.icm_holdover && !s.imu_linear_stamp_ms);
    assert(s.icm_control_losses == 1);
    assert(s.icm_attitude_losses == 0);  // a tilt pause is not a lost attitude
    assert(s.imu_generation == controllerGeneration);

    // A new BNO report can't extend the ICM's deadline during a worker pause.
    host_millis += ICM_GYRO_FRESHNESS_US / 1000;
    bno.attitude_receipt_us = micros();
    bno.attitude_stamp_ms = millis();
    publishBno(bno);
    assert(s.bno_attitude_stamp_ms == millis() && s.icm_reference.stamp_us == micros());
    assert(s.control_gyro_stamp_us == icm.stamp_us && s.icm_stamp_us == icm.stamp_us);
    assert(!s.imuFresh(millis()) && !s.imu_linear_stamp_ms);

    publishIcm(icm, estimate, false);
    const auto expiredInput = icm_control_sample::take();
    const auto& expired = expiredInput.sample;
    assert(expiredInput.count == 0);
    assert(expired.stamp_us == 0 && expired.stamp_ms == 0 && expired.ever_valid);
    assert(s.control_gyro_stamp_us == icm.stamp_us);

    bno085::current = false;
    publishBno(bno, false);
    assert(!s.bno_valid && !s.icm_reference.stamp_us);
    publishIcm(icm, estimate);
    assert(!s.imu_valid && !s.control_gyro_stamp_us && s.icm_stamp_us == icm.stamp_us);
    assert(s.icm_control_losses == 1); // a holdover and expiry count as one continuous loss
    assert(s.icm_attitude_losses == 1); // the expiry is the one the control loop sees
    // A late reader receives only four recent, ordered edges. Invalidation and
    // a changed estimator generation discard pending data before any replay.
    icm_control_sample::Sample sample;
    for (unsigned i = 1; i <= 6; ++i) {
        sample.stamp_us = 5000 * i;
        sample.rates.y = float(i);
        icm_control_sample::publish(sample);
    }
    const auto newest = icm_control_sample::take();
    assert(newest.sample.stamp_us == 30000 && newest.count == 4);
    for (unsigned i = 0; i < newest.count; ++i) {
        assert(newest.history[i].stamp_us == 5000 * (i+3));
        assert(newest.history[i].rates.y == float(i+3));
    }
    sample.stamp_us += 5000;
    icm_control_sample::publish(sample);
    ++sample.generation;
    sample.stamp_us += 5000;
    icm_control_sample::publish(sample);
    const auto restarted = icm_control_sample::take();
    assert(restarted.count == 1 && restarted.history[0].stamp_us == sample.stamp_us);
    sample.stamp_us += 5000;
    icm_control_sample::publish(sample);
    sample.stamp_us = 0;
    icm_control_sample::publish(sample);
    assert(icm_control_sample::take().count == 0);
    verifyRateReplay();
    puts("ICM/BNO publication isolation, ordered rates, holdover and expiry PASS");
}
