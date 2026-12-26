#ifdef SROT_ICM42605
#include "tasks.h"
#include "tasks/flight_watchdog.h"
#include <freertos/task.h>
#include "state_types.h"
#include "drivers/icm42605.h"
#include "drivers/nav_timing.h"
#ifdef SROT_ICM_VIBRATION_LOG
#include "drivers/sd_log.h"
#endif
#include "control/vibration.h"
#ifdef SROT_ICM_CONTROL
#include "comms/mavlink_bridge.h"
#include "comms/mav_stream.h"
#include "control/icm_control_sample.h"
#include "comms/params.h"
#include "control/inertial_attitude.h"
#endif

void Task_IcmRead(void*) {
    constexpr TickType_t retryTicks = pdMS_TO_TICKS(1);
    static_assert(retryTicks > 0, "ICM service needs a 1 ms RTOS tick");
    icm42605::Sample icm;
    uint32_t taskMaxUs = 0, previousServiceUs = 0;
    // The accelerometer runs at +-8 g (icm42605.cpp).
    static vibration::Meter vibe(8.0f * 9.80665f);
    uint32_t previousVibeStamp = 0;
#ifdef SROT_ICM_CONTROL
    constexpr float radians = .01745329252f;
    static_assert(SROT_ICM_ROLL_DEG >= -180 && SROT_ICM_ROLL_DEG <= 180 &&
                  SROT_ICM_PITCH_DEG >= -180 && SROT_ICM_PITCH_DEG <= 180 &&
                  SROT_ICM_YAW_DEG >= -180 && SROT_ICM_YAW_DEG <= 180, "ICM mounting rotation out of range");
    const auto mount = rotation::Quaternion::fromEuler(
        radians*SROT_ICM_ROLL_DEG, radians*SROT_ICM_PITCH_DEG, radians*SROT_ICM_YAW_DEG);
    constexpr float biasX = SROT_ICM_ACCEL_BIAS_X;
    constexpr float biasY = SROT_ICM_ACCEL_BIAS_Y;
    constexpr float biasZ = SROT_ICM_ACCEL_BIAS_Z;
    static_assert(biasX*biasX + biasY*biasY + biasZ*biasZ <= 1.0f,
                  "ICM accelerometer offset exceeds 1 m/s^2");
    const rotation::Vector accelBias{biasX, biasY, biasZ};
    static inertial::Attitude estimate;
    SensorState::IcmTiltReference bno;
    rotation::Vector angles;
    icm_control_sample::Sample controlSample;
    float previousLevelRoll = 0, previousLevelPitch = 0, previousYawOffset = 0;
    bool reportedHoldover = false;
    bool previousFullyReady = false;
    uint32_t controlLosses = 0, armLockMisses = 0, attitudeLosses = 0;
    bool previousEstimateFresh = false;

    // Allow BNO initialization to finish without ICM traffic on I2C0.
    // Keep raw acquisition available if the reference never comes up.
    constexpr uint32_t bnoStartupWaitMs = 12000;
    const uint32_t waitStarted = millis();
    while (millis()-waitStarted < bnoStartupWaitMs) {
        {
            StateLock lock(g_state.mtx_sensors, 0);
            if (lock.ok() && g_state.sensors.icm_reference.stamp_us) break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
#endif

    flight_watchdog::watch();
    for (;;) {
        flight_watchdog::feed();
        ++nav_timing::activity.icm;
        const uint32_t serviceUs = micros();
        const uint32_t serviceGap = serviceUs-previousServiceUs;
        if (previousServiceUs && serviceGap > taskMaxUs) taskMaxUs = serviceGap;
        previousServiceUs = serviceUs;
        const bool newSample = icm42605::service(icm);
        if (newSample) {
            const float dt = previousVibeStamp ? (icm.stamp_us - previousVibeStamp) * 1e-6f : 0.0f;
            previousVibeStamp = icm.stamp_us;
            vibe.add(icm.accel, dt);
        }
#ifdef SROT_ICM_VIBRATION_LOG
        if (newSample) sd_log::queueIcm(icm, icm42605::received());
#endif
#ifdef SROT_ICM_CONTROL
        if (newSample) {
            {
                StateLock lock(g_state.mtx_sensors, 0);
                if (lock.ok()) bno = g_state.sensors.icm_reference;
            }
            using inertial::ArmState;
            // Read the control task's published arm state: this worker outranks it
            // and cannot take mtx_control without failing whenever it preempts it.
            const ArmState armState = icm_control_sample::armed(micros(), icm_control_sample::armedMaxAgeUs);
            if (armState == ArmState::Unknown) ++armLockMisses;
            const bool disarmed = armState == ArmState::Disarmed;
            bool propulsionQuiet = disarmed;
            // The control task's published verdict on its own outputs (no lock: see
            // icm_control_sample::publishQuiet).
            if (!disarmed) propulsionQuiet = icm_control_sample::quiet(millis(), CTRL_OUTPUT_MAX_AGE_MS);
            if (disarmed && (bno.level_roll != previousLevelRoll ||
                             bno.level_pitch != previousLevelPitch)) {
                estimate.invalidate();
                previousLevelRoll = bno.level_roll;
                previousLevelPitch = bno.level_pitch;
                previousYawOffset = bno.yaw_offset;
            } else if (disarmed && bno.yaw_offset != previousYawOffset) {
                estimate.turnHeading(bno.yaw_offset-previousYawOffset);
                previousYawOffset = bno.yaw_offset;
            }
            const auto trim = rotation::Quaternion::fromEuler(previousLevelRoll, previousLevelPitch, 0);
            const auto yawReference = rotation::Quaternion::fromVector({0,0,previousYawOffset});
            const auto ref = (yawReference*bno.attitude*trim.inverse()).normalized();
            inertial::ReferenceCheck check;
            estimate.setBiasTau(g_params.icm_bias_tau);
            if (estimate.advance(icm.stamp_us, mount.rotate(icm.gyro), mount.rotate(icm.accel - accelBias),
                                 bno.stamp_us, ref, armState, propulsionQuiet, &check)) {
                angles = estimate.attitude().euler();
            }
            if (check.result != inertial::ReferenceCheck::None)
                nav_timing::reference(check, icm.stamp_us);
        }
        const uint32_t estimateNow = micros();
        const bool estimateFresh = estimate.fresh(estimateNow);
        const bool referenceFresh = estimate.referenceFresh(estimateNow);
        const bool fullyReady = estimateFresh && referenceFresh;
        if (previousFullyReady && !fullyReady) ++controlLosses;
        previousFullyReady = fullyReady;
        // ICM_CTL_LO above also counts every BNO tilt pause, which a turn or a rocking
        // hull makes by design. This counts only the attitude itself going unusable: what
        // the control loop treats as a lost IMU, and disarms on.
        if (previousEstimateFresh && !estimateFresh) ++attitudeLosses;
        previousEstimateFresh = estimateFresh;
        const bool holdover = estimateFresh && !referenceFresh; // refuses arming at once
        const bool notify = holdover && (reportedHoldover || estimate.referenceOverdue(estimateNow));
        if (notify && !reportedHoldover) {
            mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "BNO tilt stale - ICM attitude holdover");
        } else if (reportedHoldover && fullyReady) {
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, "BNO tilt reference restored");
        }
        reportedHoldover = notify;

        controlSample.stamp_us = estimateFresh ? estimate.stamp() : 0;
        controlSample.stamp_ms = estimateFresh ? millis()-(estimateNow-estimate.stamp())/1000 : 0;
        controlSample.generation = estimate.generation();
        controlSample.holdover = holdover;
        if (estimateFresh) {
            controlSample.attitude = estimate.attitude();
            controlSample.angles = angles;
            controlSample.rates = estimate.rate();
            controlSample.linear = estimate.linear();
            controlSample.pulled = estimate.pulled();
            controlSample.ever_valid = true;
        }
        icm_control_sample::publish(controlSample);
#else
        (void)newSample;
#endif

        {
            StateLock lock(g_state.mtx_sensors, 0);
            if (lock.ok()) {
                SensorState& s = g_state.sensors;
                s.icm_vibe = {vibe.level(0), vibe.level(1), vibe.level(2)};
                for (int i = 0; i < 3; ++i) s.icm_clip[i] = vibe.clipped(i);
                const uint32_t nowUs = micros();
                s.icm_gyro = {icm.gyro.x, icm.gyro.y, icm.gyro.z};
                s.icm_accel = {icm.accel.x, icm.accel.y, icm.accel.z};
                s.icm_stamp_us = icm.stamp_us;
                s.icm_missed = icm42605::missed();
                s.icm_received = icm42605::received();
                s.icm_io_errors = icm42605::ioErrors();
                s.icm_gpio_edges = icm.gpio_edges;
                s.icm_late_starts = icm.late_starts;
                s.icm_admission_deferrals = icm.admission_deferrals;
                s.icm_superseded_reads = icm.superseded_reads;
                s.icm_restarts = icm.restarts;
                s.icm_stalled_ready = icm.stalled_ready;
                s.icm_stalled_idle = icm.stalled_idle;
                s.icm_stalled_io = icm.stalled_io;
                s.icm_max_gap_us = icm.max_gap_us;
                s.icm_late_gaps = icm.late_gaps;
                s.icm_task_max_us = taskMaxUs;
                if (icm.stamp_us) {
                    const uint32_t age = nowUs-icm.stamp_us;
                    if (age > s.icm_max_age_us) s.icm_max_age_us = age;
                }
#ifdef SROT_ICM_CONTROL
                const uint32_t stamp = controlSample.stamp_ms;
                s.imu_stamp_ms = s.imu_attitude_stamp_ms = s.imu_gyro_stamp_ms = stamp;
                s.icm_holdover = controlSample.holdover;
                s.imu_linear_stamp_ms = s.icm_holdover ? 0 : stamp;
                s.imu_generation = controlSample.generation;
                s.icm_control_losses = controlLosses;
                s.icm_arm_lock_misses = armLockMisses;
                s.icm_attitude_losses = attitudeLosses;
                s.icm_bias_change = estimate.biasChange().norm()*57.29578f;
                s.imu_valid = controlSample.stamp_us != 0;
                s.control_gyro_stamp_us = controlSample.stamp_us;
                s.imu_ever_valid = controlSample.ever_valid;
                if (s.imu_valid) {
                    const auto& q = controlSample.attitude;
                    const auto& rate = controlSample.rates;
                    const auto& linear = controlSample.linear;
                    s.quat_w = q.w; s.quat_x = q.v.x; s.quat_y = q.v.y; s.quat_z = q.v.z;
                    s.roll = controlSample.angles.x;
                    s.pitch = controlSample.angles.y;
                    s.yaw = controlSample.angles.z;
                    s.gyro = {rate.x, rate.y, rate.z};
                    s.lin_accel = {linear.x, linear.y, linear.z};
                }
#endif
            }
        }
        // Wake on a conversion edge. Keep a bounded timeout for setup, deferred
        // bus admission and expiry or recovery when the interrupts stop. Samples
        // the FIFO held behind a busy bus are taken first, without waiting.
        if (!icm42605::pending()) ulTaskNotifyTake(pdTRUE, retryTicks);
    }
}
#endif
