// =============================================================================
//  control/calibration — implementation
//
//  Fully implemented: GYRO, BARO_ZERO, LEVEL, MAG (min/max hard+soft iron),
//  ACCEL_6PT (min/max over 6 faces). Motor routines (MOTOR_DETECT/MOTOR_TEST)
//  sequence each thruster via the test-override hook; ESC_RANGE and JOYSTICK are
//  timed acknowledgements (ESC endpoint programming / GCS-side joystick cal).
// =============================================================================

#include "control/calibration.h"
#include <Preferences.h>
#include <math.h>
#include "config.h"
#include "state_types.h"
#include "control/mixer.h"
#include "control/frames.h"
#include "comms/mav_stream.h"
#include "comms/mavlink_bridge.h"
#include "comms/params.h"

namespace calibration {

static const float GRAV = 9.80665f;

// --- persistence -------------------------------------------------------------
// Outcome of the last saveToNVS(), surfaced to the GCS. A silent failure here is the
// difference between "my calibration did not stick" and "my calibration did not stick and
// nothing told me", which is the state this vehicle was actually in.
static uint16_t    s_nvs_fail_n = 0;
static const char* s_nvs_fail_key = nullptr;
static uint32_t    s_nvs_saves_ok = 0;

bool saveToNVS() {
    if (!params::persistenceAllowed()) return false;
    // Snapshot the cal state under the lock, then do the slow flash writes UNLOCKED
    // so cal-lock consumers aren't stalled for the flash-commit window. Call this
    // from Core 0 (deferred) — never from the flight loop.
    CalState c;
    {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(10));
        if (!lk.ok()) return false;
        c = g_state.cal;
        g_state.cal.persist_pending = false;
    }
    // EVERY WRITE IS CHECKED. It was not, and that is how R14 (NVS partition too small)
    // stayed a mystery across several rounds: Preferences::putFloat() returns 0 on failure
    // and every return value here was discarded, so a full or unwritable partition looked
    // exactly like a successful save. A calibration you cannot trust to persist is worse
    // than one you know is not persisting.
    Preferences p;
    if (!p.begin(NVS_NS_CAL, false)) {
        s_nvs_fail_n = 1;
        s_nvs_fail_key = "<open>";
        return true;
    }
    uint16_t fails = 0;
    const char* first_fail = nullptr;
    auto putF = [&](const char* k, float v) {
        if (p.putFloat(k, v) == 0) { fails++; if (!first_fail) first_fail = k; }
    };
    putF("gyro_ox", c.gyro_offset.x); putF("gyro_oy", c.gyro_offset.y); putF("gyro_oz", c.gyro_offset.z);
    putF("acc_ox", c.accel_offset.x); putF("acc_oy", c.accel_offset.y); putF("acc_oz", c.accel_offset.z);
    putF("acc_sx", c.accel_scale.x);  putF("acc_sy", c.accel_scale.y);  putF("acc_sz", c.accel_scale.z);
    putF("mag_ox", c.mag_offset.x);   putF("mag_oy", c.mag_offset.y);   putF("mag_oz", c.mag_offset.z);
    putF("mag_sx", c.mag_scale.x);    putF("mag_sy", c.mag_scale.y);    putF("mag_sz", c.mag_scale.z);
    putF("baro_z", c.baro_zero_mbar);
    putF("lvl_r", c.level_roll_off);  putF("lvl_p", c.level_pitch_off);
    char key[8];
    for (int i = 0; i < NUM_THRUSTERS; ++i) {
        snprintf(key, sizeof(key), c.motor_dir_frame == frames::CLASS_TORPEDO7 ? "f4dir%d" : "mdir%d", i);
        if (p.putChar(key, c.motor_dir[i]) == 0) { fails++; if (!first_fail) first_fail = "mdir"; }
    }
    p.end();

    // READ BACK. A write that "succeeded" into a partition with no room is the case that
    // fooled us before, so verify a representative sample actually survived rather than
    // trusting the return codes alone.
    if (fails == 0) {
        Preferences v;
        if (v.begin(NVS_NS_CAL, true)) {
            const bool ok =
                v.getFloat("mag_sx", NAN) == c.mag_scale.x &&
                v.getFloat("mag_ox", NAN) == c.mag_offset.x &&
                v.getFloat("lvl_r",  NAN) == c.level_roll_off;
            v.end();
            if (!ok) { fails++; first_fail = "<readback>"; }
        } else {
            fails++; first_fail = "<verify-open>";
        }
    }

    s_nvs_fail_n  = fails;
    s_nvs_fail_key = first_fail;
    if (fails == 0) s_nvs_saves_ok++;
    return true;
}

uint16_t    nvsFailCount() { return s_nvs_fail_n; }
const char* nvsFailKey()   { return s_nvs_fail_key; }
uint32_t    nvsSaveOkCount() { return s_nvs_saves_ok; }

void loadFromNVS() {
    Preferences p;
    p.begin(NVS_NS_CAL, true);
    StateLock lk(g_state.mtx_cal);
    if (lk.ok()) {
        CalState& c = g_state.cal;
        c.gyro_offset = { p.getFloat("gyro_ox", 0), p.getFloat("gyro_oy", 0), p.getFloat("gyro_oz", 0) };
        c.accel_offset = { p.getFloat("acc_ox", 0), p.getFloat("acc_oy", 0), p.getFloat("acc_oz", 0) };
        c.accel_scale = { p.getFloat("acc_sx", 1), p.getFloat("acc_sy", 1), p.getFloat("acc_sz", 1) };
        c.mag_offset = { p.getFloat("mag_ox", 0), p.getFloat("mag_oy", 0), p.getFloat("mag_oz", 0) };
        c.mag_scale = { p.getFloat("mag_sx", 1), p.getFloat("mag_sy", 1), p.getFloat("mag_sz", 1) };
        c.baro_zero_mbar = p.getFloat("baro_z", 0);
        c.level_roll_off = p.getFloat("lvl_r", 0);
        c.level_pitch_off = p.getFloat("lvl_p", 0);
        char key[8];
        c.motor_dir_frame = g_params.frame_class == frames::CLASS_TORPEDO7 ? frames::CLASS_TORPEDO7 : 0;
        for (int i = 0; i < NUM_THRUSTERS; ++i) {
            snprintf(key, sizeof(key), c.motor_dir_frame == frames::CLASS_TORPEDO7 ? "f4dir%d" : "mdir%d", i);
            c.motor_dir[i] = p.getChar(key, 1);
        }
        c.loaded_from_nvs = true;
    }
    p.end();
}

// --- routine state -----------------------------------------------------------
static CalRoutine s_active = CalRoutine::NONE;
static uint32_t   s_start = 0;
static uint32_t   s_count = 0;
static double      s_ax = 0, s_ay = 0, s_az = 0;    // generic accumulators
static float       s_gyro_off0[3];                  // offsets at routine start
static float       s_level_off0[2], s_level_first[2];
static float       s_min[3], s_max[3];              // mag / accel extents
static float       s_grav6[6][3];                   // accel 6-point samples
static uint8_t     s_face_mask = 0;
static uint8_t     s_last_step = 0xFF;
static int8_t      s_motor_idx = 0;
static int         s_motor_count = NUM_THRUSTERS;
static int         s_md_phase = 0;      // motor-detect: 0=settle,1=thrust,2=detect
static uint32_t    s_md_t = 0;
static float       s_md_peak[3] = {0, 0, 0};
// Set when ANY thruster's detect was inconclusive, so the routine reports FAIL and is
// therefore never persisted (finish() only flags persist_pending on SUCCESS).
static bool        s_md_inconclusive = false;
static bool        s_motor_abort_requested = false;
static bool        s_clear_override_pending = false;
static CalFailure  s_sensor_failure = CalFailure::NONE;

static bool beginRoutine(CalRoutine r, uint32_t now) {
    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
    if (!lk.ok()) return false;
    if (r == CalRoutine::MOTOR_DETECT) {
        MotorDetectReport& report = g_state.cal.motor_detect;
        if (report.start_pending || report.terminal_pending) return false;
        if (++report.run_id == 0) ++report.run_id; // reserve zero across uint32 wrap
        report.start_pending = true;
        report.result = CalResult::NONE;
        report.valid_mask = 0;
        s_motor_abort_requested = false;
    } else {
        auto& report = g_state.cal.sensor_report;
        if (report.start_pending || report.terminal_pending) return false;
        if (++report.run_id == 0) ++report.run_id;
        report.routine = r;
        report.result = CalResult::NONE;
        report.reason = CalFailure::NONE;
        report.start_pending = true;
    }
    const auto* frame = frames::get(mixer::activeFrameClass());
    s_motor_count = frame ? frame->n : NUM_THRUSTERS;
    s_active = r; s_start = now; s_count = 0;
    s_motor_abort_requested = false;
    s_sensor_failure = CalFailure::NONE;
    s_ax = s_ay = s_az = 0;
    for (int i = 0; i < 3; ++i) { s_min[i] = 1e9f; s_max[i] = -1e9f; }
    s_face_mask = 0; s_last_step = 0xFF; s_motor_idx = 0;
    s_md_phase = 0; s_md_t = now; s_md_peak[0] = s_md_peak[1] = s_md_peak[2] = 0;
    s_md_inconclusive = false;
    g_state.cal.progress = 0;
    s_gyro_off0[0] = g_state.cal.gyro_offset.x;
    s_gyro_off0[1] = g_state.cal.gyro_offset.y;
    s_gyro_off0[2] = g_state.cal.gyro_offset.z;
    s_level_off0[0] = g_state.cal.level_roll_off;
    s_level_off0[1] = g_state.cal.level_pitch_off;
    return true;
}

static void setProgress(float pr) {
    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
    if (lk.ok()) g_state.cal.progress = pr;
}

static void clearCancelledOverride();

// Complete the active routine: record result, auto-persist to NVS, and bump the
// result sequence so the comms core can report success/failure to the GCS.
template <typename Apply>
static void finish(CalResult result, Apply apply) {
    CalRoutine done = s_active;
    if (result != CalResult::ABORT &&
        (done == CalRoutine::MOTOR_DETECT || done == CalRoutine::MOTOR_TEST)) {
        s_clear_override_pending = true;
        clearCancelledOverride();
        if (s_clear_override_pending) return;
    }

    {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
        if (!lk.ok()) return; // retain the active routine and retry its completion
        {
            if (done == CalRoutine::MOTOR_DETECT) {
                MotorDetectReport& report = g_state.cal.motor_detect;
                const uint8_t all = (uint8_t)((1u << s_motor_count) - 1u);
                if (result == CalResult::SUCCESS && report.valid_mask != all)
                    result = CalResult::FAIL;
                report.result = result;
                report.terminal_pending = true;
                for (int i=0; i<NUM_THRUSTERS; ++i) report.motor_dir[i] = g_state.cal.motor_dir[i];
                s_motor_abort_requested = false;
            } else {
                auto& report = g_state.cal.sensor_report;
                report.result = result;
                report.reason = s_sensor_failure;
                report.terminal_pending = true;
            }
            if (g_state.cal.routine == done) g_state.cal.routine = CalRoutine::NONE;
            g_state.cal.progress = 1.0f;
            g_state.cal.result = result;
            g_state.cal.last_routine = done;
            g_state.cal.result_seq++;
            // Persist every successful calibration — but flag it for the COMMS core
            // to write (NVS flash from this Core-1 flight loop would stall it).
            if (result == CalResult::SUCCESS) {
                apply(g_state.cal);
                g_state.cal.persist_pending = true;
            }
        }
    }
    s_active = CalRoutine::NONE;
}

static void finish(CalResult result = CalResult::SUCCESS) {
    finish(result, [](CalState&) {});
}

static void failSensorCalibration(CalFailure reason) {
    s_sensor_failure = reason;
    finish(CalResult::FAIL);
}

static bool driveTestMotor(int8_t motor, float thr, uint32_t dur_ms) {
    StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2));
    if (!lk.ok()) return false;
    if (g_state.thrusters.pico_recovery_pending) return false;
    g_state.thrusters.test_override = true;
    g_state.thrusters.test_motor = motor;
    g_state.thrusters.test_throttle = thr;
    g_state.thrusters.test_expire_ms = millis() + dur_ms;
    return true;
}

static void clearCancelledOverride() {
    if (!s_clear_override_pending) return;
    StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2));
    if (lk.ok()) {
        g_state.thrusters.test_override = false;
        g_state.thrusters.test_motor = -1;
        g_state.thrusters.test_throttle = 0;
        g_state.thrusters.test_expire_ms = 0;
        s_clear_override_pending = false;
    }
}

static void failOutputCalibration() {
    s_clear_override_pending = true;
    mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "Calibration failed: output unavailable");
    failSensorCalibration(CalFailure::OUTPUT_BUSY);
}

void cancelMotorDetect() {
    // Retain the clear independently of the terminal report: finish() may
    // succeed while this separate thruster lock is busy on the mode edge.
    s_clear_override_pending = true;
    if (s_active == CalRoutine::MOTOR_DETECT) {
        s_motor_abort_requested = true;
        finish(CalResult::ABORT);
    } else {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
        if (lk.ok() && g_state.cal.routine == CalRoutine::MOTOR_DETECT)
            g_state.cal.routine = CalRoutine::NONE; // requested but never started
    }
    // Separate scope/lock from calibration state; never hold two state mutexes.
    clearCancelledOverride();
}

void cancelMotorTests() {
    if (s_active == CalRoutine::MOTOR_TEST) {
        s_motor_abort_requested = true;
        s_sensor_failure = CalFailure::CANCELLED;
        finish(CalResult::ABORT);
    }
    cancelMotorDetect();
    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
    if (lk.ok() && g_state.cal.routine == CalRoutine::MOTOR_TEST)
        g_state.cal.routine = CalRoutine::NONE;
}

void update(float roll, float pitch, float yaw,
            float gx, float gy, float gz,
            float grav_x, float grav_y, float grav_z,
            float mx, float my, float mz,
            float pressure_mbar, uint32_t now, bool imu_fresh, bool pressure_fresh,
            bool gravity_fresh, bool mag_fresh) {
    clearCancelledOverride();
    if (s_clear_override_pending) return;
    // Detect a newly-requested routine. (NVS persistence is handled off-core by the
    // comms task via cal.persist_pending — no flash writes on this flight loop.)
    CalRoutine req;
    uint8_t step;
    {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
        if (!lk.ok()) return;
        req = g_state.cal.routine;
        step = g_state.cal.step;
    }

    if ((s_active == CalRoutine::MOTOR_DETECT || s_active == CalRoutine::MOTOR_TEST) &&
        (s_motor_abort_requested || req != s_active)) {
        cancelMotorTests();
        return;
    }
    if (s_active != CalRoutine::NONE && req != s_active) {
        s_sensor_failure = CalFailure::CANCELLED;
        finish(CalResult::ABORT);
        return;
    }
    if (req == CalRoutine::NONE) return;
    if (req != s_active && !beginRoutine(req, now)) return;
    if (s_sensor_failure != CalFailure::NONE) { finish(CalResult::FAIL); return; }

    uint32_t elapsed = now - s_start;
    // The corrected gyro must remain below 2.9 degrees/s throughout the
    // stationary routines. Non-finite samples fail the same gate.
    const bool still = imu_fresh && (gx * gx + gy * gy + gz * gz) <= 0.05f * 0.05f;

    switch (s_active) {
        case CalRoutine::GYRO: {
            if (!still) { failSensorCalibration(imu_fresh ? CalFailure::MOTION : CalFailure::IMU); break; }
            // Accumulate raw gyro (published + prior offset) while still.
            s_ax += gx + s_gyro_off0[0];
            s_ay += gy + s_gyro_off0[1];
            s_az += gz + s_gyro_off0[2];
            s_count++;
            setProgress(constrain(elapsed / 1500.0f, 0.0f, 1.0f));
            if (elapsed >= 1500 && s_count > 0) {
                finish(CalResult::SUCCESS, [](CalState& cal) {
                    cal.gyro_offset = {
                        (float)(s_ax / s_count), (float)(s_ay / s_count), (float)(s_az / s_count) };
                });
            }
            break;
        }

        case CalRoutine::BARO_ZERO: {
            if (!pressure_fresh || !isfinite(pressure_mbar) || pressure_mbar <= 0.0f) {
                failSensorCalibration(CalFailure::PRESSURE);
                break;
            }
            s_ax += pressure_mbar; s_count++;
            setProgress(constrain(elapsed / 1000.0f, 0.0f, 1.0f));
            if (elapsed >= 1000 && s_count > 0) {
                finish(CalResult::SUCCESS, [](CalState& cal) {
                    cal.baro_zero_mbar = (float)(s_ax / s_count);
                });
            }
            break;
        }

        case CalRoutine::LEVEL: {
            // Reconstruct raw attitude and average it as the mounting trim.
            if (s_count == 0) { s_level_first[0] = roll; s_level_first[1] = pitch; }
            const float max_drift = 0.035f;  // about 2 degrees
            if (!still || !(fabsf(roll - s_level_first[0]) <= max_drift) ||
                !(fabsf(pitch - s_level_first[1]) <= max_drift)) {
                failSensorCalibration(imu_fresh ? CalFailure::MOTION : CalFailure::IMU);
                break;
            }
            s_ax += roll + s_level_off0[0]; s_ay += pitch + s_level_off0[1]; s_count++;
            setProgress(constrain(elapsed / 1000.0f, 0.0f, 1.0f));
            if (elapsed >= 1000 && s_count > 0) {
                finish(CalResult::SUCCESS, [](CalState& cal) {
                    cal.level_roll_off = (float)(s_ax / s_count);
                    cal.level_pitch_off = (float)(s_ay / s_count);
                });
            }
            break;
        }

        case CalRoutine::MAG: {
#if !BNO_USE_MAG
            (void)mx; (void)my; (void)mz;
            failSensorCalibration(CalFailure::UNSUPPORTED);
            break;
#else
            float v[3] = { mx, my, mz };
            if (!imu_fresh || !mag_fresh || !isfinite(mx) || !isfinite(my) || !isfinite(mz)) {
                failSensorCalibration(CalFailure::IMU);
                break;
            }
            for (int i = 0; i < 3; ++i) { s_min[i] = min(s_min[i], v[i]); s_max[i] = max(s_max[i], v[i]); }
            setProgress(constrain(elapsed / 15000.0f, 0.0f, 1.0f));   // 15 s rotate
            if (elapsed >= 15000) {
                float rng[3], avg = 0;
                for (int i = 0; i < 3; ++i) { rng[i] = (s_max[i] - s_min[i]) * 0.5f; avg += rng[i]; }
                if (rng[0] < 1.0f || rng[1] < 1.0f || rng[2] < 1.0f) {
                    failSensorCalibration(CalFailure::RANGE);
                    break;
                }
                avg /= 3.0f;
                finish(CalResult::SUCCESS, [&](CalState& cal) {
                    cal.mag_offset = { (s_max[0] + s_min[0]) * 0.5f,
                                       (s_max[1] + s_min[1]) * 0.5f,
                                       (s_max[2] + s_min[2]) * 0.5f };
                    cal.mag_scale = { avg / rng[0], avg / rng[1], avg / rng[2] };
                });
            }
            break;
#endif  // BNO_USE_MAG
        }

        case CalRoutine::ACCEL_6PT: {
            // Abort if the GCS never drives the 6 positions (avoid hanging at N/6).
            if (elapsed > 120000) { failSensorCalibration(CalFailure::TIMEOUT); break; }
            // Capture one gravity sample each time the GCS advances the step (0..5).
            if (step != s_last_step && step < 6) {
                if (!imu_fresh || !gravity_fresh || !isfinite(grav_x) ||
                    !isfinite(grav_y) || !isfinite(grav_z)) {
                    failSensorCalibration(CalFailure::IMU);
                    break;
                }
                if (!still) { failSensorCalibration(CalFailure::MOTION); break; }
                s_grav6[step][0] = grav_x; s_grav6[step][1] = grav_y; s_grav6[step][2] = grav_z;
                s_face_mask |= (1 << step);
                s_last_step = step;
            }
            setProgress((float)__builtin_popcount(s_face_mask) / 6.0f);
            if (s_face_mask == 0x3F) {   // all 6 faces captured
                float mn[3] = { 1e9f, 1e9f, 1e9f }, mx3[3] = { -1e9f, -1e9f, -1e9f };
                for (int f = 0; f < 6; ++f)
                    for (int a = 0; a < 3; ++a) { mn[a] = min(mn[a], s_grav6[f][a]); mx3[a] = max(mx3[a], s_grav6[f][a]); }
                if (mx3[0] - mn[0] <= 0.2f || mx3[1] - mn[1] <= 0.2f ||
                    mx3[2] - mn[2] <= 0.2f) {
                    failSensorCalibration(CalFailure::RANGE);
                    break;
                }
                finish(CalResult::SUCCESS, [&](CalState& cal) {
                    float off[3], scale[3];
                    for (int a = 0; a < 3; ++a) {
                        off[a] = (mx3[a] + mn[a]) * 0.5f;
                        const float half = (mx3[a] - mn[a]) * 0.5f;
                        scale[a] = GRAV / half;
                    }
                    cal.accel_offset = {off[0], off[1], off[2]};
                    cal.accel_scale = {scale[0], scale[1], scale[2]};
                });
            }
            break;
        }

        case CalRoutine::MOTOR_DETECT: {
            if (!imu_fresh || !isfinite(gx) || !isfinite(gy) || !isfinite(gz)) {
                s_clear_override_pending = true;
                clearCancelledOverride();
                failSensorCalibration(CalFailure::IMU);
                break;
            }
            // ArduSub-style per-motor detect (run in water, ARMED): settle until
            // gyro quiet, pulse the motor up, compare the measured gyro to the
            // frame's expected angular factor, and CORRECT MOTn_DIR by what it finds.
            //
            // "Correct by", not "set to" — that distinction is the whole fix, see the
            // DETECT phase below.
            float gmag = sqrtf(gx * gx + gy * gy + gz * gz);
            if (s_motor_idx >= s_motor_count) {
                finish(s_md_inconclusive ? CalResult::FAIL : CalResult::SUCCESS); break;
            }
            if (s_md_phase == 0) {                 // SETTLE — hold neutral, wait quiet 500 ms
                if (!driveTestMotor(-1, 0, 100)) { failOutputCalibration(); break; }
                if (gmag > 0.15f) s_md_t = now;
                if (now - s_md_t >= 500) { s_md_phase = 1; s_md_t = now;
                                           s_md_peak[0] = s_md_peak[1] = s_md_peak[2] = 0; }
            } else if (s_md_phase == 1) {          // THRUST — pulse up, capture peak PROJECTION
                if (!driveTestMotor((int8_t)s_motor_idx, 0.30f, 200)) { failOutputCalibration(); break; }
                // Project the LIVE gyro sample onto this motor's expected angular direction
                // and keep the signed peak of that projection.
                //
                // This replaces three independent per-axis peaks, which could not be combined
                // afterwards: they are captured at different instants, so they are three
                // scalars, not a vector, and a dot product formed from them is meaningless.
                // Projecting each sample as it arrives keeps the measurement a true vector
                // operation.
                {
                    float e[3]; mixer::motorAngular(s_motor_idx, e[0], e[1], e[2]);
                    const float en = sqrtf(e[0]*e[0] + e[1]*e[1] + e[2]*e[2]);
                    if (en > 0.1f) {
                        const float proj = (gx*e[0] + gy*e[1] + gz*e[2]) / en;
                        if (fabsf(proj) > fabsf(s_md_peak[0])) s_md_peak[0] = proj;
                    }
                    // Cross-axis residual: the part of the response NOT along e. If this
                    // rivals the projection the measurement is not trustworthy.
                    const float gmag2 = gx*gx + gy*gy + gz*gz;
                    const float along = (en > 0.1f) ? (gx*e[0] + gy*e[1] + gz*e[2]) / en : 0.0f;
                    const float resid = sqrtf(fmaxf(0.0f, gmag2 - along*along));
                    if (resid > s_md_peak[1]) s_md_peak[1] = resid;
                }
                if (now - s_md_t >= 500) s_md_phase = 2;
            } else {                                // DETECT — sign vs expected
                // Decide on the PROJECTION, not on one "dominant" axis.
                //
                // The old code picked dom = argmax|e[a]| with a STRICT >, which is degenerate
                // for this frame. mixer.cpp gives the horizontal motors (0,0,+-1) -- yaw only,
                // unambiguous -- but every vertical motor (+-1,+-1,0), so |roll| == |pitch|
                // and dom NEVER left 0. All four verticals were judged on roll alone with an
                // equally large pitch term discarded. At the surface the hull is stiff in
                // roll/pitch from buoyancy and free in heave, so that roll term is small and
                // cross-coupled -- and in the 2026-08-07 water test it came out wrong for all
                // four verticals while the horizontals, decided on a clean isolated yaw
                // signal, came out right. That exact split is what the projection removes.
                const float peak  = s_md_peak[0];
                const float resid = s_md_peak[1];

                // Require a real response AND that it is mostly along the expected direction.
                if (fabsf(peak) > 0.05f && fabsf(peak) > resid) {
                    // WHAT WE JUST MEASURED IS AN AGREEMENT, NOT AN ABSOLUTE DIRECTION.
                    // The thrust pulse above is driven through in.dir[] — the test-override
                    // branch in task_control_loop calls oneToDshot(test_throttle,
                    // in.dir[motor]) — so the response we measured is the thruster's
                    // response WITH its current correction already applied.
                    //
                    // Storing that agreement as the new absolute cal therefore discards the
                    // correction it was measured through. With c = cal.motor_dir,
                    // p = MOT_n_DIRECTION and s = the thruster's intrinsic sign:
                    //
                    //     agreement       = c*p*s
                    //     OVERWRITE: c' = c*p*s        -> effective c'*p = c*s  -> result = c
                    //     COMPOSE:   c' = c*(c*p*s)=p*s -> effective c'*p = s   -> result = +1
                    //
                    // The overwrite form converges ONLY when c was already +1, and locks in
                    // the existing error otherwise — so a thruster that starts wrong stays
                    // wrong through any number of detect runs, and no amount of re-running
                    // MOTOR_DETECT can ever fix it. That is exactly how two thrusters on the
                    // 4.5 hull stayed inverted while the other six were fine.
                    //
                    // Composing is correct from ANY starting state in one pass, and is
                    // idempotent: a second run measures agreement = +1 and changes nothing.
                    // The projection is already expressed IN the expected direction, so its
                    // sign IS the agreement -- no per-axis comparison needed.
                    int8_t agree = (peak > 0) ? 1 : -1;
                    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
                    if (lk.ok()) {
                        int8_t cur = g_state.cal.motor_dir[s_motor_idx];
                        if (cur == 0) cur = 1;          // never multiply a stored 0 to 0
                        g_state.cal.motor_dir[s_motor_idx] = (int8_t)(cur * agree);
                        g_state.cal.motor_detect.valid_mask |= (uint8_t)(1u << s_motor_idx);
                    } else s_md_inconclusive = true;
                } else {
                    // INCONCLUSIVE — LEAVE THE STORED VALUE ALONE.
                    //
                    // This used to default to +1 and store it. So a detect run that measured
                    // nothing — in air, or on a restrained hull, where 0.30 throttle moves
                    // the gyro far less than the 0.05 rad/s gate — silently reset every
                    // thruster to +1, reported SUCCESS, and got persisted to flash. A
                    // calibration routine must never destroy a good calibration as its
                    // failure mode. Not writing makes a failed detect a no-op.
                    s_md_inconclusive = true;
                }
                s_motor_idx++; s_md_phase = 0; s_md_t = now;
                if (s_motor_idx >= s_motor_count) {
                    // FAIL keeps persist_pending clear, so an inconclusive run cannot reach
                    // flash and cannot be mistaken for a completed calibration.
                    finish(s_md_inconclusive ? CalResult::FAIL : CalResult::SUCCESS); break;
                }
            }
            setProgress((float)s_motor_idx / s_motor_count);
            break;
        }

        case CalRoutine::MOTOR_TEST: {
            // Simple sequence: each thruster at a gentle throttle for 1 s.
            const uint32_t PER = 1000;
            int idx = elapsed / PER;
            if (idx >= s_motor_count) { finish(); break; }
            if (!driveTestMotor((int8_t)idx, 0.15f, PER)) { failOutputCalibration(); break; }
            setProgress((float)idx / s_motor_count);
            break;
        }

        case CalRoutine::ESC_RANGE:
        case CalRoutine::JOYSTICK: {
            // ESC endpoint programming is done with a dedicated procedure; joystick
            // calibration is GCS-side. Acknowledge over ~1 s and complete.
            setProgress(constrain(elapsed / 1000.0f, 0.0f, 1.0f));
            if (elapsed >= 1000) finish();
            break;
        }

        default:
            finish();
            break;
    }
}

}  // namespace calibration
