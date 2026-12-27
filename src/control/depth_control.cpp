// =============================================================================
//  control/depth_control — implementation
// =============================================================================

#include "control/flight_iram.h"
#include "control/depth_control.h"
#ifdef SROT_ICM_CONTROL
#include "control/depth_rate_aid.h"
#include "control/depth_estimator.h"
#endif
#include "control/pid.h"
#include "comms/params.h"

namespace depth {

static PID   s_pid;
static float s_target = 0;
// The target's own vertical speed for this tick (m/s, positive down), from the AUTO ramp
// (depth_ramp.h) or the stick. The damping term acts on the measured speed less this, so
// the loop no longer brakes a descent it was asked for. Consumed by each update().
static float s_target_rate = 0;
static const float STICK_DEADBAND = 0.05f;
static constexpr float MAX_INTEGRATED_DEPTH_ERROR = 1.0f; // metre-seconds
static constexpr uint32_t PRESSURE_RATE_MAX_GAP_MS = 150; // three periods of the slower, 20 Hz profile
static constexpr float PRESSURE_RATE_RC = .12f;          // seconds
static bool s_pressure_timing = false;
static uint32_t s_pressure_stamp_ms = 0, s_rate_stamp_ms = 0;
static float s_rate_depth = 0, s_down_rate = 0;
static bool s_pressure_rate_ready = false;
#ifdef SROT_ICM_CONTROL
static RateAid s_rate_aid;
static uint32_t s_accel_stamp_us = 0;
static float s_down_accel = 0;
// DEPTH_EST_W: depth and vertical velocity fused from pressure and the ICM. Runs on
// every control tick, armed or not, so it is settled before a depth mode starts.
static Estimator s_est;
static bool s_est_used = false;
#endif
// Last error/output of the REAL controller, for telemetry. Lets the water test confirm the
// armed loop matches what preview() showed on the bench.
static float s_last_err = 0, s_last_out = 0;
#ifdef SROT_ICM_CONTROL
static bool s_updated;
void beginControlTick() { s_updated = false; }
bool updatedThisTick() { return s_updated; }
#endif
// When update() last actually executed. Without this, s_last_err/s_last_out are a FROZEN
// REGISTER whenever the controller is not running -- disarmed, or armed in a mode that does
// not use the depth loop -- while still being published at full rate. A consumer cannot tell
// "the loop settled at zero" from "the loop has never run", and the ROS workspace gates arming on
// exactly that distinction (it refuses to arm while |DEPTH_OUT| >= 0.90). A stale value is
// strictly worse than an absent one: absence fails their guard closed, staleness passes it
// for the wrong reason. 0 = never run.
static uint32_t s_last_run_ms = 0;
// DEPTH_FLTE state: the depth the P and I terms act on. A single 20 Hz pressure sample
// can step several centimetres, and unfiltered P turns that step straight into a heave
// kick that the roll pair (which also carries heave) passes on as a jerk.
static float s_filt_depth = 0;
static bool  s_filt_ready = false;
// DEPTH_SLEW state: the last output, so the next one moves at most DEPTH_SLEW per second.
static float s_prev_out = 0;
static bool  s_out_ready = false;
// The cascade (DEPTH_VEL_MAX > 0): depth error becomes a desired vertical speed, clamped,
// and the PID tracks that speed with its integrator on velocity error, as ArduSub's
// position controller does. Water on 2026-12-15: a buoyant hull needs about -0.2 heave to
// break the surface; once under, that push became a plunge 5 to 17 cm past the goal,
// because the single loop asked 6 m/s of descent per metre of error and its integrator
// sat outside any limit. Here a plunge exceeds the clamped speed and is braked at once.
static constexpr float CASCADE_IMAX = 0.5f;   // heave output the velocity integrator may hold
static constexpr float TRIM_STILL_S = 2.0f;   // a hold must be still this long to teach the trim
static constexpr float TRIM_TAU_S = 10.0f;    // and teaches it this slowly
static float s_trim = NAN;                    // learned hold trim, heave output (up positive)
static float s_trim_still_s = 0;
static float s_cascade_last_depth = NAN;

void reset(float current_depth) {
    s_target = current_depth;
    s_pid.reset();
    s_rate_stamp_ms = 0;
    s_down_rate = 0;
    s_pressure_rate_ready = false;
#ifdef SROT_ICM_CONTROL
    s_rate_aid = {};
#endif
    // A reset controller has no valid error/output until it runs again. Clearing this stops
    // the pre-reset values from being reported as if they described the new state.
    s_last_run_ms = 0;
    s_filt_ready = false;
    s_out_ready = false;
    s_cascade_last_depth = current_depth;
    s_trim_still_s = 0;
}

float holdTrim() { return isfinite(s_trim) ? s_trim : g_params.depth_trim; }

void setTarget(float depth_m, float rate_m_s) { s_target = depth_m; s_target_rate = isfinite(rate_m_s) ? rate_m_s : 0.0f; }
float target() { return s_target; }
void  setAuthority(float delivered, float requested) { s_pid.setDirectionalAuthority(delivered, requested); }
float integral() { return s_pid.integral(); }
void  bleedIntegral(float amount) { s_pid.bleedIntegral(amount); }
float integralOutput() { return s_pid.integralOutput(); }
float bleedIntegralOutput(float amount) { return s_pid.bleedIntegralOutput(amount); }

void setPressureSampleStamp(uint32_t stamp_ms) {
    s_pressure_timing = true;
    if (!stamp_ms && s_pressure_stamp_ms) {
        s_rate_stamp_ms = 0;
        s_pressure_rate_ready = false;
#ifdef SROT_ICM_CONTROL
        s_rate_aid = {};
#endif
    }
    s_pressure_stamp_ms = stamp_ms;
}

#ifdef SROT_ICM_CONTROL
void setVerticalAcceleration(uint32_t stamp_us, float down_accel) {
    s_accel_stamp_us = stamp_us;
    s_down_accel = down_accel;
    s_est.accel(stamp_us, down_accel);
}

void observe(float meas_depth) {
    s_est.pressure(s_pressure_timing ? s_pressure_stamp_ms : 0, meas_depth, g_params.depth_est_w);
}

bool estimatorInUse() { return s_est_used; }
float estimatedVelocity() { return s_est.velocity(); }
float estimatedDepth() { return s_est.depth(); }
#endif

static float pressureRate(float depth_m, uint32_t now_ms) {
    if (!s_pressure_stamp_ms || now_ms-s_pressure_stamp_ms >= PRESSURE_RATE_MAX_GAP_MS ||
        !isfinite(depth_m)) {
        s_rate_stamp_ms = 0;
        s_down_rate = 0;
        s_pressure_rate_ready = false;
    } else if (s_pressure_stamp_ms != s_rate_stamp_ms) {
        const uint32_t elapsed = s_pressure_stamp_ms-s_rate_stamp_ms;
        s_pressure_rate_ready = s_rate_stamp_ms && elapsed < PRESSURE_RATE_MAX_GAP_MS;
        if (s_pressure_rate_ready) {
            const float seconds = elapsed*.001f;
            const float rate = (depth_m-s_rate_depth)/seconds;
            s_down_rate += seconds/(PRESSURE_RATE_RC+seconds)*(rate-s_down_rate);
        } else {
            s_down_rate = 0;
        }
        s_rate_depth = depth_m;
        s_rate_stamp_ms = s_pressure_stamp_ms;
    }
    float downRate = s_down_rate;
#ifdef SROT_ICM_CONTROL
    if (s_pressure_rate_ready) {
        downRate += s_rate_aid.update(micros(), s_accel_stamp_us, s_down_accel,
                                     s_down_rate, PRESSURE_RATE_RC);
    } else {
        s_rate_aid = {};
    }
#endif
    return downRate;
}

// The cascade's tick. Not inlined and not in IRAM: update() lives there with no room left,
// and this runs once a control tick.
static __attribute__((noinline)) float cascade(float depth, float down_rate, float target_rate,
                                               float vmax, float dt) {
    float out;
    const float e = depth - s_target;                     // positive: too deep
    const float vdes = constrain(-g_params.depth_pos_p * e + target_rate, -vmax, vmax);
    s_pid.setGains(g_params.depth_vel_p, g_params.depth_vel_i, 0.0f);
    s_pid.setLimits(CASCADE_IMAX, 1.0f);
    // Once a descent takes the whole hull under (DEPTH_SEAT_M), the integral that broke
    // the surface is surplus: replace it with the learned hold trim.
    const float seat = g_params.depth_seat_m;
    if (seat > 0.0f && isfinite(s_cascade_last_depth) && s_cascade_last_depth <= seat &&
        depth > seat && s_target > seat)
        s_pid.setIntegralOutput(holdTrim());
    s_cascade_last_depth = depth;
    out = s_pid.update(-vdes, -down_rate, dt);           // up frame: positive ascends
    // Learn the trim from still holds only, slowly, and keep it in this boot.
    if (fabsf(e) < 0.03f && fabsf(down_rate) < 0.03f && target_rate == 0.0f && dt > 0.0f) {
        s_trim_still_s += dt;
        if (s_trim_still_s > TRIM_STILL_S) {
            if (!isfinite(s_trim)) s_trim = g_params.depth_trim;
            s_trim += dt / (TRIM_TAU_S + dt) * (s_pid.integralOutput() - s_trim);
            s_trim = constrain(s_trim, -CASCADE_IMAX, CASCADE_IMAX);
        }
    } else {
        s_trim_still_s = 0;
    }
    return out;
}

SROT_FLIGHT_IRAM float update(float stick_throttle, float meas_depth, float dt, float& target_out) {
    const uint32_t now_ms = millis();

    // Active stick moves the target (up = ascend = decrease depth).
    float target_rate = s_target_rate;
    s_target_rate = 0.0f;
    if (fabsf(stick_throttle) > STICK_DEADBAND) {
        s_target -= stick_throttle * MAX_CLIMB_MS * dt;
        target_rate = -stick_throttle * MAX_CLIMB_MS;
        if (s_target < 0) { s_target = 0; target_rate = 0.0f; }
    }

    target_out = s_target;

    // Run the PID in ALTITUDE (= −depth), not depth, because that is the frame its
    // OUTPUT lives in: positive heave means ascend.
    //
    // This was inverted. The old code did `update(s_target, meas_depth)`, so a target
    // DEEPER than the current depth gave a POSITIVE error and hence a positive heave
    // demand — which ascends. It commanded the opposite of what it wanted, on every axis
    // of the depth loop. The old comment ("positive error → push down, since the mixer's
    // throttle column is −1") is where the slip happened: the −1 column combined with
    // "a positive motor command pushes the vehicle DOWN" (docs/THRUSTER_MAP.md) means
    // positive throttle ASCENDS. Two negatives, read as one.
    //
    // Corroborating the convention from three independent places: THRUSTER_MAP.md's axis
    // table ("throttle (heave): positive means ascend"), DEPTH_LOST_ASCENT being applied
    // as a positive value to surface without a sensor, and MANUAL mode passing the pilot's
    // throttle straight through (MANUAL_CONTROL z > 500 = up).
    //
    // Negating the INPUTS rather than the output is a readability choice, not a correctness
    // one: for this PID the two are provably identical from zero state (the integrator and
    // filtered derivative are both linear, and negating everything swaps the anti-windup's
    // push_high/push_low tests symmetrically, so the integrate-or-hold decision is
    // unchanged). Working in altitude is preferred because error, output, integrator and
    // derivative then all share ONE frame — which is exactly the confusion that produced the
    // bug in the first place.
    //
    // Worked through, subject named explicitly each time (shorthand is how this went wrong):
    //   err = setpoint - measurement = (-target) - (-measured) = measured - target
    //   measured DEEPER than target   -> err > 0 -> heave > 0 -> ascend  (back toward target)
    //   measured SHALLOWER than target -> err < 0 -> heave < 0 -> descend (back toward target)
    //   SURFACE failsafe, target 0 at 3 m -> err = +3 -> ascend
    //
    // The water tests of 2026-08-06/07 (the old Dubomini hull) closed the depth loop in
    // DEPTH_HOLD, and on 2026-12-15 it held 0.20 to 0.21 m in AUTO on this one. After a change of
    // sensor or sign, verify it on the bench (hand-move the sensor): the SURFACE failsafe depends on it.
    // Positive downward motion needs upward damping. Include it in the PID
    // torque sum before conditional integration and the output clamp.
    float down_rate = s_pressure_timing ? pressureRate(meas_depth, now_ms) : 0.0f;
    // DEPTH_FLTE: first-order low-pass on measured depth for P and I. The damping term
    // keeps its own timestamped pressure-rate filter above.
    float depth = meas_depth;
    const float fc = g_params.depth_flte;
#ifdef SROT_ICM_CONTROL
    // The fused estimate replaces both the differentiated pressure and the low-pass
    // whenever it is ready; the pressure path above keeps running so a fallback
    // (ICM stale, Bar30 gap, DEPTH_EST_W 0) needs no warm-up.
    s_est_used = s_pressure_timing && g_params.depth_est_w > 0.0f &&
                 s_est.ready(micros(), now_ms);
    if (s_est_used) {
        down_rate = s_est.velocity();
        depth = s_est.depth();
        s_filt_depth = depth;   // a fallback continues from here, not from a stale filter
        s_filt_ready = true;
    } else
#endif
    if (fc > 0.0f && isfinite(meas_depth) && dt > 0.0f) {
        if (!s_filt_ready) {
            s_filt_depth = meas_depth;
            s_filt_ready = true;
        } else {
            const float rc = 1.0f / (6.2831853f * fc);
            s_filt_depth += dt / (rc + dt) * (meas_depth - s_filt_depth);
        }
        depth = s_filt_depth;
    } else {
        s_filt_depth = meas_depth;
        s_filt_ready = isfinite(meas_depth);
    }
    const float vmax = g_params.depth_vel_max;
    float out;
    if (vmax > 0.0f && s_pressure_timing) {
        out = cascade(depth, down_rate, target_rate, vmax, dt);
    } else {
        // The single loop (DEPTH_VEL_MAX 0). The depth tune bounded accumulated error;
        // convert that bound to the PID's heave-output units each tick so live Ki edits
        // preserve the ceiling.
        s_pid.setGains(g_params.depth_p, g_params.depth_i, s_pressure_timing ? 0.0f : g_params.depth_d);
        const float integralLimit = fminf(1.0f, fmaxf(0.0f, g_params.depth_i) * MAX_INTEGRATED_DEPTH_ERROR);
        s_pid.setLimits(integralLimit, 1.0f);
        const float damping = s_pressure_timing ? g_params.depth_d*(down_rate - target_rate) : 0.0f;
        out = s_pid.update(-s_target, -depth, dt, damping);
    }
    // DEPTH_SLEW: the heave demand ramps instead of stepping. At 2/s full heave is
    // reached in 0.5 s, which keeps the SURFACE failsafe prompt.
    const float slew = g_params.depth_slew;
    if (slew > 0.0f && s_out_ready && dt > 0.0f && isfinite(out)) {
        const float step = slew * dt;
        if (out > s_prev_out + step) out = s_prev_out + step;
        if (out < s_prev_out - step) out = s_prev_out - step;
    }
    s_prev_out = out;
    s_out_ready = isfinite(out);
    s_last_err  = (-s_target) - (-depth);   // == depth - s_target, as the loop saw it
    s_last_out  = out;
#ifdef SROT_ICM_CONTROL
    s_updated = true;
#endif
    s_last_run_ms = now_ms;
    return out;
}

SROT_FLIGHT_IRAM float surface(float meas_depth, float dt) {
    // Entered from a mode that ran no depth loop: start the ascent where the hull is,
    // not from a stale target. And never hold a target below a hull that is rising
    // faster than the ramp on its own buoyancy: that would push it back down.
    static float s_top = INFINITY, s_smooth = 0;      // the shallowest it has been near the surface
    static uint32_t s_rose_ms = 0;
    static bool s_up = false;
    const uint32_t now = millis();
    if (!outputFresh() || !isfinite(s_target)) { reset(meas_depth); s_top = INFINITY; s_up = false; }
    const bool near = isfinite(meas_depth) && meas_depth < FS_SURFACE_DEPTH_M;
    if (near) {
        if (!isfinite(s_top)) { s_smooth = meas_depth; s_top = meas_depth; s_rose_ms = now; }
        s_smooth += dt / (0.3f + dt) * (meas_depth - s_smooth);     // the sensor's own noise is 1 cm
        if (s_smooth < s_top - 0.005f) { s_top = s_smooth; s_rose_ms = now; }
    } else if (!isfinite(meas_depth) || meas_depth > FS_SURFACE_DEPTH_M + 0.1f) {
        s_top = INFINITY;                                          // not up yet, or sunk again
    }
    // "No further" counts only while it is pushed all the way: a hull that hung 13 cm under was not yet, and a crest was taken for the surface.
    if (!isfinite(s_top)) s_up = false;
    else if (!s_up && s_target > -SURFACE_PAST_M) s_rose_ms = now;
    else if (now - s_rose_ms >= SURFACE_TOP_MS) s_up = true;
    if (s_up) {
        // It rises no further, so this is the surface for this hull. Hold it just under: one
        // that floats needs no thrust for that, a heavy one is kept up.
        s_target = s_top + SURFACE_UNDER_M;
        s_target_rate = 0.0f;
    } else {
        if (isfinite(meas_depth)) s_target = fminf(s_target, meas_depth);
        s_target = fmaxf(-SURFACE_PAST_M, s_target - SURFACE_ASCENT_M_S * dt);
        s_target_rate = s_target > -SURFACE_PAST_M ? -SURFACE_ASCENT_M_S : 0.0f;   // rising: negative down-rate
    }
    float target;
    const float out = update(0, meas_depth, dt, target);
    if (out >= 0.0f || !isfinite(s_top)) return out;
    s_prev_out = 0;                                                // up here, never push it down
    s_last_out = 0;
    return 0.0f;
}

// --- OBSERVABILITY: prove the sign without arming ----------------------------
//
// AUDIT R1 has stood since the beginning: this loop has NEVER run closed, because the Bar30
// was not fitted during development. The documented bench check is "enter DEPTH_HOLD and
// hand-move the vehicle" — but that only works in WATER. In air, lifting the vehicle a whole
// metre changes the pressure by ~0.12 mbar, about 1.2 mm of equivalent depth: far too small
// to exercise anything. So the check as written could not actually be performed on a bench,
// which is a large part of why it never was.
//
// This makes the loop READABLE instead. `preview()` runs the same PID class over the same
// error expression against a SEPARATE instance, so the sign can be read straight off
// telemetry with the vehicle DISARMED and nothing spinning. Pressurise the Bar30 by hand
// (a thumb over the port is plenty) and watch DEPTH_CMD.
//
// EXPECTED, and this is the whole question:
//   measured DEEPER than target  -> DEPTH_CMD POSITIVE -> ascend  (back toward target)
//   measured SHALLOWER than target -> DEPTH_CMD NEGATIVE -> descend (back toward target)
// A demand that moves AWAY from the target means the sign is still inverted. Do not dive.
//
// Separate instance on purpose: sharing the flight PID would wind up its integrator while
// disarmed and hand a primed controller to the next arm.
// PROPORTIONAL ONLY, deliberately. The first version of this ran a full PID and it was
// useless: a preview is fed a CONSTANT error every telemetry tick, so the integrator wound
// straight up to the +/-1 limit and DEPTH_CMD sat pinned at 1.0 regardless of the input.
// It reported "inverted" for a loop that is in fact correct.
//
// For a SIGN test the integral and derivative terms are noise — only the sense of the error
// matters, and P alone shows it instantaneously with no state to accumulate. The real
// controller's full PID output is separately observable as DEPTH_OUT once armed.
float preview(float meas_depth, float tgt) {
    // Same error expression as update(): altitude frame, err = (-tgt) - (-meas) = meas - tgt.
    const float err = (-tgt) - (-meas_depth);
    float out = g_params.depth_p * err;
    if (out >  1.0f) out =  1.0f;
    if (out < -1.0f) out = -1.0f;
    return out;
}

float lastError()  { return s_last_err; }
float lastOutput() { return s_last_out; }

bool outputFresh() {
    if (s_last_run_ms == 0) return false;                 // never run since boot/reset
    return (millis() - s_last_run_ms) <= DEPTH_OUT_FRESH_MS;
}

}  // namespace depth
