// =============================================================================
//  control/motor_tune — implementation
// =============================================================================

#include "control/motor_tune.h"
#include "control/mixer.h"
#include "control/frames.h"
#include "thruster_link_proto.h"
#include "comms/params.h"
#include "comms/ui_log.h"
#include "comms/mav_stream.h"       // queueStatusText (Core-1 safe)
#include "comms/mavlink_bridge.h"   // MAV_SEVERITY_*
#include <math.h>

namespace motor_tune {

// --- tuning schedule ---------------------------------------------------------
static const float    SPIN_STEP    = 0.005f;
static const uint32_t SPIN_STEP_MS = 150;
static const int16_t  SPIN_RPM     = 200;      // rpm that counts as "spinning"
static const uint32_t SPIN_HOLD_MS = 200;      // must exceed SPIN_RPM this long → min-spin found
static const float    FF_LEVELS[3] = { 0.30f, 0.50f, 0.70f };
static const uint32_t FF_SETTLE_MS = 800;      // hold each FF level this long
static const float    RELAY_A      = 0.12f;    // PI-relay throttle amplitude about the bias
static const int      MIN_PERIODS  = 5;
static const uint32_t PI_TIMEOUT   = 6000;
static const uint32_t RPM_MAX_AGE_MS = 50;

enum Phase { P_SPINUP = 0, P_FF, P_PI, P_DONE_MOTOR };

static int      s_motor = -1;      // motor under test (-1 = idle)
static int      s_motor_count = NUM_THRUSTERS;
static int      s_phase = 0;
static uint32_t s_t0    = 0;       // phase start
static float    s_out   = 0;       // current commanded throttle
static const char* s_failure = nullptr;

// spin-up
static uint32_t s_spin_ok_since = 0;
static uint32_t s_spin_step_ms = 0;
// feedforward
static int      s_ff_i = 0;
static float    s_ff_acc = 0; static int s_ff_n = 0;
// PI relay
static float    s_pi_bias = 0.5f, s_pi_target = 0;
static int      s_sign = 0; static uint32_t s_last_cross = 0;
static float    s_amp = 0, s_period_sum = 0; static int s_period_n = 0;

// accumulators across motors
static float    s_acc_spin = 0, s_acc_ff = 0, s_acc_kp = 0, s_acc_ki = 0;
static int      s_spin_n = 0, s_ff_n_motors = 0, s_pi_n = 0;

static void beginMotor(int m) {
    s_motor = m; s_phase = P_SPINUP; s_out = 0; s_spin_ok_since = 0;
    s_spin_step_ms = millis();
    s_ff_i = 0; s_ff_acc = 0; s_ff_n = 0;
    char b[24]; snprintf(b, sizeof(b), "MTune motor %d", m + 1); ui_log::set(b);
}

void start() {
    s_failure = nullptr;
    s_acc_spin = s_acc_ff = s_acc_kp = s_acc_ki = 0;
    s_spin_n = s_ff_n_motors = s_pi_n = 0;
    const auto* frame = frames::get(mixer::activeFrameClass());
    s_motor_count = frame ? frame->n : NUM_THRUSTERS;
    beginMotor(0);
    s_t0 = millis();
}

void abort() { s_motor = -1; }
const char* failureReason() { return s_failure; }

static void finishAndSave() {
    if (s_spin_n > 0 || s_ff_n_motors > 0 || s_pi_n > 0) {
        if (s_spin_n) g_params.mot_spin_min = s_acc_spin / s_spin_n;
        // NOTE: deliberately does NOT write RPM_IDLE. The measured rpm at
        // break-away is hundreds; writing it into the RPM_IDLE *setpoint* made the Pico
        // command that rpm whenever the sticks were centred
        // (pico/main.cpp: "if (centred && g_rpm_idle >= 1.0f) target = g_rpm_idle"), so
        // after one motor tune every arm spun all 8 thrusters with no pilot input —
        // and it persisted across reboots. Dynamic idle stays an opt-in the pilot sets.
        if (s_ff_n_motors) g_params.rpm_ff_a = s_acc_ff / s_ff_n_motors;
        if (s_pi_n) {
            g_params.rpm_kp = s_acc_kp / s_pi_n;
            g_params.rpm_ki = s_acc_ki / s_pi_n;
        }
        params::requestSaveAll();            // Core 0 writes flash
        char b[64];
        const bool complete = s_spin_n == s_motor_count &&
                              s_ff_n_motors == s_motor_count && s_pi_n == s_motor_count;
        if (!complete) s_failure = "Disarmed: motor tune partial measurements";
        snprintf(b, sizeof(b), "MTune measured: spin %d/%d FF %d PI %d",
                 s_spin_n, s_motor_count, s_ff_n_motors, s_pi_n);
        ui_log::set(complete ? "MTune complete" : "MTune partial");
        mav_stream::queueStatusText(complete ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, b);
    } else {
        s_failure = "Disarmed: motor tune no valid measurements";
        ui_log::set("MTune: no data");
        mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                    "MTune: no motor spun - check ESCs/arming");
    }
    s_motor = -1;
}

// Advance to the next motor, or finish.
static void nextMotor() {
    if (s_motor + 1 < s_motor_count) { beginMotor(s_motor + 1); s_t0 = millis(); }
    else finishAndSave();
}

bool update(const int16_t rpm[NUM_THRUSTERS], const uint32_t rpm_stamp_ms[NUM_THRUSTERS],
            float dt, uint32_t now,
            int& active_motor, float& out_throttle) {
    (void)dt;
    active_motor = s_motor; out_throttle = 0;
    if (s_motor < 0) return false;
    int m = s_motor;
    if (!rpm_stamp_ms[m] || now - rpm_stamp_ms[m] > RPM_MAX_AGE_MS) {
        s_failure = "Disarmed: motor tune RPM data lost";
        abort();
        active_motor = -1;
        return false;
    }
    float meas = fabsf((float)rpm[m]);

    switch (s_phase) {
        // (1) Ramp throttle up until the motor reliably spins → min-spin + idle rpm.
        case P_SPINUP: {
            if (meas > SPIN_RPM) { if (s_spin_ok_since == 0) s_spin_ok_since = now; }
            else {
                s_spin_ok_since = 0;
                if (now - s_spin_step_ms >= SPIN_STEP_MS) {
                    s_out += SPIN_STEP;
                    s_spin_step_ms = now;
                }
            }
            if (s_spin_ok_since && now - s_spin_ok_since > SPIN_HOLD_MS) {
                s_acc_spin += s_out;                 // min active throttle
                ++s_spin_n;
                s_phase = P_FF; s_ff_i = 0; s_t0 = now; s_out = FF_LEVELS[0];
            } else if (s_out >= 0.95f) {             // never spun → skip this motor
                nextMotor();
            }
            break;
        }
        // (2) Hold a few throttle levels, fit FF_A = throttle / rpm.
        case P_FF: {
            s_out = FF_LEVELS[s_ff_i];
            if (now - s_t0 > FF_SETTLE_MS) {
                if (meas > SPIN_RPM) { s_ff_acc += s_out / meas; s_ff_n++; }
                s_ff_i++; s_t0 = now;
                if (s_ff_i >= 3) {
                    // 1/RPM_MAX is full throttle at full speed. A slope 3 times away from it
                    // is a bad RPM reading, not a thruster: leave the motor out, and the
                    // tune says it is partial instead of saving the number.
                    const float full = (g_params.rpm_max > 1.0f) ? g_params.rpm_max : DEF_RPM_MAX;
                    const float slope = s_ff_n ? s_ff_acc / s_ff_n * full : 0.0f;
                    if (s_ff_n == 3 && slope > 1.0f / 3.0f && slope < 3.0f) {
                        s_acc_ff += s_ff_acc / s_ff_n;
                        ++s_ff_n_motors;
                    }
                    // Set up the PI relay about the mid level, target ~ that level's rpm.
                    s_pi_bias = FF_LEVELS[1];
                    s_pi_target = (s_ff_n > 0) ? (s_pi_bias / (s_ff_acc / s_ff_n)) : 2000.0f;
                    s_sign = 0; s_last_cross = 0; s_amp = 0; s_period_sum = 0; s_period_n = 0;
                    s_phase = P_PI; s_t0 = now;
                }
            }
            break;
        }
        // (3) Relay the throttle on the RPM-error sign; measure the limit cycle → kp/ki.
        case P_PI: {
            float err = meas - s_pi_target;
            // Schmitt-trigger half-cycles of the error.
            float hyst = 0.03f * s_pi_target;
            int ns = s_sign;
            if (err >  hyst) ns = 1; else if (err < -hyst) ns = -1;
            s_out = constrain(s_pi_bias + ((ns > 0) ? -RELAY_A : RELAY_A), 0.05f, 0.95f);
            if (ns != s_sign && s_sign != 0) {
                if (s_last_cross) { s_period_sum += (now - s_last_cross); s_period_n++; }
                s_last_cross = now;
                s_amp = max(s_amp, fabsf(err));
            }
            if (ns != 0) s_sign = ns;
            if (s_period_n >= MIN_PERIODS || now - s_t0 > PI_TIMEOUT) {
                if (s_period_n >= MIN_PERIODS && s_amp > 1.0f && s_period_sum > 0.0f) {
                    float Tu = 2.0f * (s_period_sum / s_period_n) / 1000.0f;
                    // Ultimate gain of the throttle→rpm plant, normalized to throttle units.
                    // RPM_MAX is GCS-editable with no lower clamp and is a divisor here; at 0
                    // the whole expression collapses to Ku = 0, so the tune would silently
                    // write an all-zero PI gain set. Guarded the same way thrust_trim.cpp
                    // guards the identical param.
                    const float rpm_full = (g_params.rpm_max > 1.0f) ? g_params.rpm_max : DEF_RPM_MAX;
                    float Ku = 4.0f * RELAY_A / ((float)M_PI * (s_amp / rpm_full));
                    float Kp = constrain(0.33f * Ku, 0.0f, 4.0f);
                    const float ki_per_second = constrain(Kp / (0.5f * Tu), 0.0f, 1.0f);
                    const float Ki = ki_per_second * TL_OUT_PERIOD_US * 1e-6f;
                    s_acc_kp += Kp; s_acc_ki += Ki;
                    ++s_pi_n;
                }
                nextMotor();
            }
            break;
        }
        default: nextMotor(); break;
    }

    active_motor = s_motor; out_throttle = (s_motor >= 0) ? s_out : 0;
    return (s_motor >= 0);
}

float progress() {
    if (s_motor < 0) return (s_spin_n > 0) ? 1.0f : 0.0f;
    return (float)s_motor / (float)s_motor_count;
}

}  // namespace motor_tune
