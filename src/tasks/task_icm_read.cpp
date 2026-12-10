#ifdef SROT_ICM42605
#include "tasks.h"
#include "state_types.h"
#include "drivers/icm42605.h"
#ifdef SROT_ICM_VIBRATION_LOG
#include "drivers/sd_log.h"
#endif
#ifdef SROT_ICM_CONTROL
#include "comms/mavlink_bridge.h"
#include "comms/mav_stream.h"
#include "control/inertial_attitude.h"
#include "control/mixer.h"
#endif

void Task_IcmRead(void*) {
    constexpr TickType_t period = pdMS_TO_TICKS(1);
    static_assert(period > 0, "ICM service needs a 1 ms RTOS tick");
    TickType_t last = xTaskGetTickCount();
    icm42605::Sample icm;
    uint32_t taskMaxUs = 0, previousServiceUs = 0;
#ifdef SROT_ICM_CONTROL
    constexpr float radians = .01745329252f;
    static_assert(SROT_ICM_ROLL_DEG >= -180 && SROT_ICM_ROLL_DEG <= 180 &&
                  SROT_ICM_PITCH_DEG >= -180 && SROT_ICM_PITCH_DEG <= 180 &&
                  SROT_ICM_YAW_DEG >= -180 && SROT_ICM_YAW_DEG <= 180, "ICM mounting rotation out of range");
    const auto mount = rotation::Quaternion::fromEuler(
        radians*SROT_ICM_ROLL_DEG, radians*SROT_ICM_PITCH_DEG, radians*SROT_ICM_YAW_DEG);
    static inertial::Attitude estimate;
    SensorState::IcmTiltReference bno;
    rotation::Vector angles;
    float previousLevelRoll = 0, previousLevelPitch = 0, previousYawOffset = 0;
    bool reportedHoldover = false;
    bool previousFullyReady = false;
    uint32_t controlLosses = 0;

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
    last = xTaskGetTickCount();
#endif

    for (;;) {
        const uint32_t serviceUs = micros();
        const uint32_t serviceGap = serviceUs-previousServiceUs;
        if (previousServiceUs && serviceGap > taskMaxUs) taskMaxUs = serviceGap;
        previousServiceUs = serviceUs;
        const bool newSample = icm42605::service(icm);
#ifdef SROT_ICM_VIBRATION_LOG
        if (newSample) sd_log::queueIcm(icm, icm42605::received());
#endif
#ifdef SROT_ICM_CONTROL
        if (newSample) {
            {
                StateLock lock(g_state.mtx_sensors, 0);
                if (lock.ok()) bno = g_state.sensors.icm_reference;
            }
            bool disarmed = false;
            {
                StateLock lock(g_state.mtx_control, 0);
                disarmed = lock.ok() && !g_state.control.armed;
            }
            bool propulsionQuiet = disarmed;
            if (!disarmed) {
                StateLock lock(g_state.mtx_thrusters, 0);
                if (lock.ok()) {
                    const auto& thrusters = g_state.thrusters;
                    const int16_t neutral = mixer::dutyToDshot(0.0f);
                    propulsionQuiet = thrusters.output_valid && thrusters.output_stamp_ms &&
                        millis()-thrusters.output_stamp_ms < CTRL_OUTPUT_MAX_AGE_MS &&
                        !thrusters.test_override;
                    for (int16_t demand : thrusters.throttle) {
                        propulsionQuiet = propulsionQuiet &&
                            (demand == DSHOT_DISARMED || demand == neutral);
                    }
                }
            }
            if (disarmed && (bno.level_roll != previousLevelRoll ||
                             bno.level_pitch != previousLevelPitch ||
                             bno.yaw_offset != previousYawOffset)) {
                estimate.invalidate();
                previousLevelRoll = bno.level_roll;
                previousLevelPitch = bno.level_pitch;
                previousYawOffset = bno.yaw_offset;
            }
            const auto trim = rotation::Quaternion::fromEuler(previousLevelRoll, previousLevelPitch, 0);
            const auto yawReference = rotation::Quaternion::fromVector({0,0,previousYawOffset});
            const auto ref = (yawReference*bno.attitude*trim.inverse()).normalized();
            if (estimate.advance(icm.stamp_us, mount.rotate(icm.gyro), mount.rotate(icm.accel),
                                 bno.stamp_us, ref, disarmed, propulsionQuiet)) {
                angles = estimate.attitude().euler();
            }
        }
        const uint32_t estimateNow = micros();
        const bool estimateFresh = estimate.fresh(estimateNow);
        const bool referenceFresh = estimate.referenceFresh(estimateNow);
        const bool fullyReady = estimateFresh && referenceFresh;
        if (previousFullyReady && !fullyReady) ++controlLosses;
        previousFullyReady = fullyReady;
        const bool holdover = estimateFresh && !referenceFresh;
        if (holdover && !reportedHoldover) {
            mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "BNO tilt stale - ICM attitude holdover");
        } else if (reportedHoldover && fullyReady) {
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, "BNO tilt reference restored");
        }
        reportedHoldover = holdover;
#else
        (void)newSample;
#endif

        {
            StateLock lock(g_state.mtx_sensors, 0);
            if (lock.ok()) {
                SensorState& s = g_state.sensors;
                const uint32_t nowUs = micros();
                s.icm_gyro = {icm.gyro.x, icm.gyro.y, icm.gyro.z};
                s.icm_accel = {icm.accel.x, icm.accel.y, icm.accel.z};
                s.icm_stamp_us = icm.stamp_us;
                s.icm_missed = icm42605::missed();
                s.icm_received = icm42605::received();
                s.icm_io_errors = icm42605::ioErrors();
                s.icm_gpio_edges = icm.gpio_edges;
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
                const bool usable = estimate.fresh(nowUs);
                const uint32_t stamp = usable ? millis()-(nowUs-estimate.stamp())/1000 : 0;
                s.imu_stamp_ms = s.imu_attitude_stamp_ms = s.imu_gyro_stamp_ms = stamp;
                s.icm_holdover = usable && !estimate.referenceFresh(nowUs);
                s.imu_linear_stamp_ms = s.icm_holdover ? 0 : stamp;
                s.imu_generation = estimate.generation();
                s.icm_control_losses = controlLosses;
                s.imu_valid = usable;
                s.control_gyro_stamp_us = usable ? estimate.stamp() : 0;
                if (usable) {
                    const auto q = estimate.attitude();
                    const auto rate = estimate.rate();
                    const auto linear = estimate.linear();
                    s.quat_w = q.w; s.quat_x = q.v.x; s.quat_y = q.v.y; s.quat_z = q.v.z;
                    s.roll = angles.x; s.pitch = angles.y; s.yaw = angles.z;
                    s.gyro = {rate.x, rate.y, rate.z};
                    s.lin_accel = {linear.x, linear.y, linear.z};
                    s.imu_ever_valid = true;
                }
#endif
            }
        }
        const TickType_t now = xTaskGetTickCount();
        if (now-last >= period) last = now;
        vTaskDelayUntil(&last, period);
    }
}
#endif
