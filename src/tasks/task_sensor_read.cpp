// =============================================================================
//  Task_SensorRead (Core 1) — BNO085 and Bar30 depth on Bus0
//  ICM profiles sample their primary gyro in Task_IcmRead.
//
//  BNO085 polled every cycle (500 Hz task, INT-gated). Bar30 is slow
//  (~a few ms/conversion) so conversions advance across ticks at ~20 Hz.
//  Sensor-frame calibration offsets from CalState are applied before publishing.
// =============================================================================

#include "tasks.h"
#include "config.h"
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"   // MAV_SEVERITY_* for the notices below
#include "comms/mav_stream.h"       // queueStatusText: Core-1-safe alignment notices
#include "control/yaw_ref.h"
#ifdef SROT_ICM_CONTROL
#include "control/icm_control_sample.h"   // the published arm state
#endif
#include "drivers/bno085.h"
#include "drivers/bar30.h"
#include "drivers/bar30_bus.h"
#include "drivers/analog_mon.h"
#ifdef SROT_ICM42605
#include <Wire.h>
#include "drivers/nav_timing.h"
#endif

extern volatile uint32_t g_stack_hw[6];   // [1] = this task's stack high-water

void Task_SensorRead(void* pv) {
    const TickType_t period = pdMS_TO_TICKS(1000 / TASK_SENSOR_HZ);
    uint32_t stk_cnt = 0;

    analog_mon::begin();

    // Sensor bring-up runs here (Core 1) so the 3 s BNO085 cold-boot delay does
    // NOT block task creation / the MAVLink heartbeat on Core 0.
    bno085::begin();
    bar30::begin();
#ifdef SROT_ICM42605
    // The BNO reads' 8 ms minimum, for the Bar30 too. The patched IDF driver skips a
    // transfer whose budget went waiting behind the ICM for the port; at 4 ms that
    // skipped ~43 Bar30 transactions a minute at rest. A single refusal now
    // restarts a conversion pair on the next poll. The legacy IDF driver's bus
    // recovery can still exceed this.
    Wire.setTimeOut(8);
    uint32_t bnoMaxUs = 0, baroMaxUs = 0;
#endif
    TickType_t last = xTaskGetTickCount();

    bno085::Sample imu;
    bar30::Sample  baro;
#ifdef SROT_ICM42605
    bool pressurePending = false;
    uint32_t lastPressureMs = 0;
#endif
    analog_mon::Sample an;

    // Battery and leak every 100 ms of clock time. A count of passes stretched to seconds
    // whenever a pass was slow (issue #51), and that is when the depth is being watched.
    static const uint32_t ANLG_PERIOD_MS = 100;
    uint32_t anlg_ms = 0;

    for (;;) {
#ifdef SROT_ICM42605
        ++nav_timing::activity.sensor;
        nav_timing::mark(nav_timing::Snapshot);
#endif
        // --- Snapshot the calibration inputs we need (short lock) ---
        float baro_zero = 1013.25f;
        Vec3f gyro_off;
        static float level_r = 0, level_p = 0;
        {
            StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
            if (lk.ok()) {
                baro_zero = (g_state.cal.baro_zero_mbar > 0) ? g_state.cal.baro_zero_mbar : 1013.25f;
                gyro_off  = g_state.cal.gyro_offset;
                level_r   = g_state.cal.level_roll_off;
                level_p   = g_state.cal.level_pitch_off;
            }
        }

        // --- BNO every cycle ---
#ifdef SROT_ICM42605
        nav_timing::mark(nav_timing::Imu);
        const uint32_t bnoStart = micros();
#endif
        bool imu_new = bno085::poll(imu);
#ifdef SROT_ICM_CONTROL
        // Publish tilt before pressure, ADC, yaw alignment or calibration work.
        // Retry a missed publication without refreshing the receipt timestamp.
        {
            static uint32_t published = 0;
            const uint32_t stamp = bno085::attitudeValid() && imu.acc_accuracy
                                 ? imu.attitude_receipt_us : 0;
            if (stamp != published) {
                StateLock lock(g_state.mtx_sensors, 1);
                if (lock.ok()) {
                    auto& reference = g_state.sensors.icm_reference;
                    reference.attitude = {imu.qw, {imu.qx, imu.qy, imu.qz}};
                    reference.level_roll = level_r;
                    reference.level_pitch = level_p;
                    reference.yaw_offset = yaw_ref::offset();
                    reference.stamp_us = published = stamp;
                } else {
                    nav_timing::referenceLockMiss();
                }
            }
        }
#endif
#ifdef SROT_ICM42605
        const uint32_t baroStart = micros();
        const uint32_t bnoDuration = baroStart-bnoStart;
        if (bnoDuration > bnoMaxUs) bnoMaxUs = bnoDuration;
        nav_timing::mark(nav_timing::Pressure);
#endif

        // --- Bar30, one conversion step per tick; it backs off by itself on failure ---
        uint32_t requested;
        if (bar30::takeCheck(requested)) {
            bool allowed = false;
            {
#ifdef SROT_ICM_CONTROL
                // The control task's published arm state: a zero-wait lock here cancelled
                // the check as "busy" whenever the control task held mtx_control.
                allowed = icm_control_sample::armed(micros(), icm_control_sample::armedMaxAgeUs) ==
                              inertial::ArmState::Disarmed && millis()-requested < 250;
#else
                StateLock lock(g_state.mtx_control, 0);
                allowed = lock.ok() && !g_state.control.armed && millis()-requested < 250;
#endif
                if (allowed) bar30::requestRecovery(); // state only, no bus access
            }
            if (!allowed) bar30::reportRecovery("Bar30 check cancelled: armed, busy or old", true);
        }
        bool baro_new = (bar30::poll(baro, baro_zero) == bar30::Poll::SAMPLE);
#ifdef SROT_ICM42605
        const uint32_t baroDuration = micros()-baroStart;
        if (baroDuration > baroMaxUs) baroMaxUs = baroDuration;
#endif
        if (baro_new) {

            // --- Auto-zero the barometer when it has NEVER been calibrated ---------------
            //
            // Without a stored CAL_BARO_Z the fallback above is 1013.25 mbar, i.e. STANDARD
            // sea level -- which is not where anyone actually is. At ~990 mbar ambient that
            // is a fixed ~0.24 m of phantom depth on a vehicle sitting in air, and after an
            // NVS erase (the recommended reflash path) every board starts that way. Depth is
            // the one signal whose loop has never run closed in AUTO (it has in DEPTH_HOLD,
            // in water, 2026-08-06/07); handing it a known-wrong
            // reference to start from is the wrong default.
            //
            // Strictly bounded, because a self-zeroing depth sensor is dangerous if it fires
            // at the wrong moment:
            //   * only when there is NO stored calibration (a real one always wins),
            //   * only DISARMED,
            //   * only once per boot,
            //   * only on air pressure (300 mbar to BARO_AUTOZERO_MAX_MBAR), so a sensor that is
            //     already underwater or reading garbage cannot latch itself as "the surface".
            // It is NOT persisted -- an operator's deliberate calibration is still the only
            // thing that survives a reboot. This just stops "uncalibrated" from meaning
            // "confidently wrong".
            static bool s_autozero_done = false;
            if (baro_new && !s_autozero_done && baro.pressure_mbar > 300.0f
                         && baro.pressure_mbar < BARO_AUTOZERO_MAX_MBAR) {
                bool cal_absent = false, armed_now = true;
                { StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
                  if (lk.ok()) cal_absent = !(g_state.cal.baro_zero_mbar > 0); }
                { StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2));
                  if (lk.ok()) armed_now = g_state.control.armed; }
                bool zero_committed = false;
                if (cal_absent && !armed_now) {
                    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
                    if (lk.ok() && !(g_state.cal.baro_zero_mbar > 0)) {
                        g_state.cal.baro_zero_mbar = baro.pressure_mbar;
                        zero_committed = true;
                    }
                }
                if (zero_committed) {
                    s_autozero_done = true;
                    baro_zero = baro.pressure_mbar;
                    char b[64];
                    snprintf(b, sizeof(b), "Depth auto-zeroed at %.1f mbar (not saved)",
                             baro.pressure_mbar);
                    mav_stream::queueStatusText(MAV_SEVERITY_WARNING, b);
                    baro.depth_m = bar30::depthAt(baro_zero);
                }
            }
        }

        // --- Battery / discrete, by clock time (see ANLG_PERIOD_MS) ---
        if (millis() - anlg_ms >= ANLG_PERIOD_MS) {
            anlg_ms = millis();
#ifdef SROT_ICM42605
            nav_timing::mark(nav_timing::Analog);
#endif
            analog_mon::read(an, g_params.pm1_vmult, BATT_CURR_MULT,
                             g_params.leak_en > 0.5f);
        }

        // --- Apply calibration (sensor frame) ---
#ifdef SROT_ICM42605
        nav_timing::mark(nav_timing::Calibration);
#endif
        float gx = imu.gyro_x - gyro_off.x;
        float gy = imu.gyro_y - gyro_off.y;
        float gz = imu.gyro_z - gyro_off.z;

        // --- One-shot magnetic yaw reference (MAG_YAW_REF) ---
        // Runs BEFORE the mtx_sensors lock on purpose: yaw_ref::update() takes mtx_cal
        // and mtx_control, and nesting those inside mtx_sensors is how you build a
        // lock-order deadlock. It only needs this cycle's local `imu` sample anyway.
        //
        // MAG_ALIGN is a momentary re-trigger. Honour it only while DISARMED — dropping
        // the offset mid-dive would step the heading-hold target and swing the vehicle.
        if (g_params.mag_align >= 0.5f) {
            bool armed_now = false;
            { StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2));
              if (lk.ok()) armed_now = g_state.control.armed; }
            if (armed_now) {
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                            "MAG_ALIGN refused: disarm first");
            } else {
                yaw_ref::reset();
            }
            g_params.mag_align = 0.0f;      // momentary: consume the trigger either way
        }
        yaw_ref::update(imu.mag_x, imu.mag_y, imu.mag_z, imu.mag_accuracy,
                        imu.roll, imu.pitch, imu.yaw,   // the chip's own tilt: so is the field
                        bno085::attitudeValid());
        // One line per transition, not per cycle — including refusals, so a failed
        // alignment is never silent (it would otherwise look like the param does nothing).
        if (yaw_ref::takeStateChange()) {
            yaw_ref::State st = yaw_ref::state();
            uint8_t sev = (st == yaw_ref::State::LOCKED)   ? MAV_SEVERITY_INFO
                        : (st == yaw_ref::State::SAMPLING) ? MAV_SEVERITY_INFO
                                                           : MAV_SEVERITY_WARNING;
            mav_stream::queueStatusText(sev, yaw_ref::stateText());
        }
        const float yaw_abs_off = yaw_ref::offset();   // 0 unless an alignment locked


#if (!defined(SROT_ICM42605) || defined(SROT_ICM_CONTROL)) && !defined(SROT_ICM_OUTPUT_ISOLATED)
        // Skip automatic calibration saves during temporary ICM captures.
        // Restoring the ESP32 image does not restore the BNO085's own flash.
        // --- Persist the BNO085's OWN calibration once it is worth persisting ---------
        //
        // This is the fix for "the magnetometer calibration is lost after a power cycle".
        // The part keeps its hard/soft-iron solution in its own flash and only writes it
        // when asked; nothing ever asked, so every boot restarted at accuracy 0.
        //
        // Save while DISARMED. Disarmed matters twice:
        // sh2_saveDcdNow() blocks on a round trip, and a solution converged next to eight
        // thrusters pulling current is not one worth freezing into flash.
        {
            static bool armed_cache = false;
            { StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2));
              if (lk.ok()) armed_cache = g_state.control.armed; }
            // THRESHOLD IS 2, NOT 3, and that is the whole bug this replaces.
            //
            // yaw_ref refuses below accuracy 2. Requiring 3 to save meant a board sitting at
            // 2 -- good enough to align with -- never wrote its DCD, so the next boot started
            // at 0 again and the operator saw "Mag yaw ref refused: mag not calibrated" for
            // ever no matter how carefully they calibrated. Accuracy cannot climb past a
            // fresh start without a saved DCD, and the DCD was never saved without a high
            // accuracy: a closed loop with no entry point.
            //
            // Save at 2, then save AGAIN whenever accuracy improves, so the stored solution
            // tracks the best one seen rather than the first adequate one.
            static uint8_t s_saved_at_acc = 0;
            if (!armed_cache && imu.mag_accuracy >= 2 && imu.mag_accuracy > s_saved_at_acc) {
                if (bno085::saveCalibration()) s_saved_at_acc = imu.mag_accuracy;
            }
        }
        if (bno085::takeDcdAnnounce()) {
            char b[64];
            snprintf(b, sizeof(b), "IMU cal SAVED to sensor flash (mag acc %u/3)",
                     (unsigned)imu.mag_accuracy);
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, b);
        }
        // A save that was ATTEMPTED and failed is worth hearing about exactly once -- the
        // silent version of this is what made the calibration look like it was saving when
        // nothing was.
        if (bno085::takeDcdFailAnnounce()) {
            mav_stream::queueStatusText(MAV_SEVERITY_ERROR,
                                        "IMU cal save FAILED (sensor refused sh2_saveDcdNow)");
        }
#endif
        if (bno085::takeCalConfigAnnounce()) {
            mav_stream::queueStatusText(MAV_SEVERITY_INFO,
                                        "IMU dynamic calibration ON - rotate to converge");
        }

        // NOT DISABLING THE MAG REPORT. It was implemented and backed out on the bench.
        //
        // The idea was sound -- the mag never feeds attitude (6-DOF GAME_ROTATION_VECTOR), so
        // after yaw_ref locks the report has no consumer, and dropping it would cut SHTP
        // traffic on a bus polled without the INT line. But the BNO085 and the Bar30 share
        // I2C0, and issuing an SHTP sensor-config transaction while a Bar30 conversion is in
        // flight produced garbage pressure (608 -> 744 mbar on a healthy sensor) and a PANIC
        // reset. The traffic saving was never measured; the corruption was.
        //
        // If this is revisited it needs an I2C0 mutex shared with bar30, not a bare call from
        // this loop. bno085::setMagReportEnabled() is left in place, unused, for that work.

#ifdef SROT_ICM42605
        // Retain a completed conversion on a publication lock miss. A newer
        // sample supersedes it. Never change its age or mask a health fault.
        pressurePending = baro_new || (pressurePending && bar30::healthy() &&
                          millis()-baro.stamp_ms < DEPTH_STALE_MS);
        baro_new = pressurePending;
#endif
        // --- Publish under mtx_sensors (short lock, skip cycle if contended) ---
#ifdef SROT_ICM42605
        nav_timing::mark(nav_timing::Publish);
#endif
        // The extra braces MATTER: without them the StateLock lives to the end of the
        // for-body and the mutex is held across vTaskDelayUntil() below — i.e. this task
        // sleeps to its next deadline still owning mtx_sensors. That pushed the lock's
        // duty cycle to ~100 %, so every other task's timed take could miss, which is
        // where arming's "state busy" disarm came from. Keep the guard scoped.
        {
        StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(2));
        if (lk.ok()) {
            SensorState& s = g_state.sensors;
            if (imu_new) {
#ifndef SROT_ICM_CONTROL
                s.quat_w = imu.qw; s.quat_x = imu.qx; s.quat_y = imu.qy; s.quat_z = imu.qz;
                // Apply AHRS mounting trim to roll/pitch. Mag/accel are published
                // raw; their calibration is applied by the consumers that use them.
                s.roll = imu.roll - level_r; s.pitch = imu.pitch - level_p;
                // Yaw carries the one-shot magnetic offset (0 unless MAG_YAW_REF locked),
                // so heading-hold, absolute TURNs, ATTITUDE and VFR_HUD all see ONE
                // consistent yaw. Wrap here, not at each consumer.
                {
                    float y = imu.yaw + yaw_abs_off;
                    while (y >  (float)M_PI) y -= 2.0f * (float)M_PI;
                    while (y < -(float)M_PI) y += 2.0f * (float)M_PI;
                    s.yaw = y;
                }
                s.lin_accel  = { imu.lin_x, imu.lin_y, imu.lin_z };
                s.gyro       = { gx, gy, gz };
#endif
                s.gravity    = { imu.grav_x, imu.grav_y, imu.grav_z };
                s.mag        = { imu.mag_x, imu.mag_y, imu.mag_z };
                s.cal_accel  = imu.acc_accuracy;
                s.cal_gyro   = imu.gyro_accuracy;
                s.cal_mag    = imu.mag_accuracy;
            }
            // Freshness-based validity (false during a BNO reset-recovery window);
            // roll/pitch/yaw above hold their last-good value across a reset.
            // Publish invalidation even when a reset produced no accepted report.
#ifndef SROT_ICM_CONTROL
            s.imu_stamp_ms = imu.attitude_stamp_ms;
            s.imu_attitude_stamp_ms = imu.attitude_stamp_ms;
            s.imu_gyro_stamp_ms = imu.gyro_stamp_ms;
            s.imu_linear_stamp_ms = imu.linear_stamp_ms;
            s.imu_generation = imu.generation;
            s.imu_valid = bno085::attitudeValid();
            if (s.imu_valid) s.imu_ever_valid = true;
#endif
            s.imu_gravity_stamp_ms = imu.gravity_stamp_ms;
            s.imu_mag_stamp_ms = imu.mag_stamp_ms;
#ifdef SROT_ICM42605
            s.icm_bno_max_us = bnoMaxUs;
            s.icm_baro_max_us = baroMaxUs;
#endif
#ifdef SROT_ICM_CONTROL
            s.bno_gyro = {gx, gy, gz};
            s.bno_angles = {imu.roll-level_r, imu.pitch-level_p, imu.yaw+yaw_abs_off};
            s.bno_linear = {imu.lin_x,imu.lin_y,imu.lin_z};
            s.bno_linear_stamp_ms = imu.linear_stamp_ms;
            s.bno_gyro_stamp_ms = imu.gyro_stamp_ms;
            s.bno_attitude_stamp_ms = imu.attitude_stamp_ms;
            s.bno_valid = bno085::attitudeValid();
#endif
            s.bno_reset_count = bno085::resetCount();
            if (baro_new) {
                s.depth_m       = baro.depth_m;
                s.pressure_mbar = baro.pressure_mbar;
                s.water_temp_c  = baro.temp_c;
                s.baro_stamp_ms = baro.stamp_ms ? baro.stamp_ms : 1; // zero is reserved for no sample
#ifdef SROT_ICM42605
                pressurePending = false;
#endif
            }
            // OUTSIDE the `if (baro_new)`: health must be able to go FALSE without a
            // successful read, or the flag can only ever be cleared by the very event that
            // is failing to happen. Driver health also requires a valid pressure conversion
            // after the last successful PROM load.
            s.baro_valid = bar30::healthy();
            // Battery source (0=off, 1=local ADC, 2=ESP-NOW aux). There is one
            // local battery-voltage ADC (BATT_VOLT); the 2nd battery is ESP-NOW.
            // aux = THRUSTER battery (2nd board, ESP-NOW). Treat it as absent unless the
            // link is actually fresh — it holds its last value on link loss, and a held
            // voltage must not keep a failsafe (or motor compensation) alive.
            bool  aux_ok = s.aux_valid && (s.aux_stamp_ms != 0) &&
                           (millis() - s.aux_stamp_ms < ESPNOW_STALE_MS);
            float aux = aux_ok ? s.aux_voltage : 0.0f;
            int src1 = (int)g_params.pm1_src, src2 = (int)g_params.pm2_src;
            if      (src1 == 1) { s.pm1_voltage = an.volt; s.pm1_present = true; }
            else if (src1 == 2) { s.pm1_voltage = aux;     s.pm1_present = (aux > 0.05f); }
            else                { s.pm1_voltage = 0;       s.pm1_present = false; }
            // src2 == 1 is the DEPRECATED alias for 2, not a second ADC. There is exactly one
            // voltage divider on this board, so "1" never had an implementation and fell
            // through to off IN SILENCE — blanking the OLED box, Battery 2, the mixer's
            // voltage linearisation AND the low-thruster-battery failsafe from one stale
            // parameter. Found set to 1 on the vehicle's own board (2026-08-02) while ESP-NOW
            // was up and delivering 15.4 V. Accepting it costs nothing and cannot pick a wrong
            // source, because ESP-NOW is the only source PM2 can physically have.
            if      (src2 == 2 || src2 == 1) { s.pm2_voltage = aux; s.pm2_present = (aux > 0.05f); }
            else                             { s.pm2_voltage = 0;   s.pm2_present = false; }
            s.curr_a      = an.curr;
            s.leak        = an.leak;
            // s.kill_switch is set from the 2nd board over ESP-NOW, not here.
        }
        }   // <- mtx_sensors released HERE, before the delay below
#ifdef SROT_ICM42605
        if (baro_new && !pressurePending) {
            const uint32_t now = millis();
            nav_timing::pressure(lastPressureMs ? now-lastPressureMs : 0, now-baro.stamp_ms);
            lastPressureMs = now;
        }
#endif

        // Report stack headroom ~1 Hz (diagnostic for overflow reboots).
        if (++stk_cnt >= TASK_SENSOR_HZ) { stk_cnt = 0; g_stack_hw[1] = uxTaskGetStackHighWaterMark(nullptr); }

#ifdef SROT_ICM42605
        const TickType_t now = xTaskGetTickCount();
        nav_timing::tick(nav_timing::Sensor, now-last > period);
        nav_timing::mark(nav_timing::Sleep);
        if (now-last >= period) last = now;
#endif
        vTaskDelayUntil(&last, period);
    }
}
