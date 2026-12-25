// =============================================================================
//  control/attitude_control — implementation
// =============================================================================

#include "control/flight_iram.h"
#include <math.h>
#include "control/attitude_control.h"
#include "control/pid.h"
#include "control/rotation.h"
#include "comms/params.h"
#ifdef SROT_ICM_CONTROL
#include "control/icm_control_sample.h"
#include "control/inertial_attitude.h"
#endif

namespace attitude {

static const float DEG2RAD = 0.01745329252f;

// Inner rate PIDs, one per axis.
static PID s_rate_roll, s_rate_pitch, s_rate_yaw;
// A board turn's cruise asks the yaw rate integrator to hold, one tick at a time, so the
// rate it tracks through the turn does not charge an integral the end of the turn must
// pay back as overshoot. Cleared after each use: a mode change mid-turn releases it.
static bool s_hold_yaw_integrator = false;
static uint32_t s_gyro_stamp_us = 0;
#ifdef SROT_ICM_CONTROL
static rotation::Quaternion s_attitude;
static rotation::Vector s_shaped_rate;
static float s_filtered_rates[3];
static bool s_rate_filter_valid;
static uint8_t s_feedback_updated = 0;
static icm_control_sample::RateSample s_rate_history[icm_control_sample::historySize];
static unsigned s_rate_history_count = 0;

rotation::Vector rateFeedbackScale() {
    return {(s_feedback_updated & 1) ? s_rate_roll.feedbackScale() : NAN,
            (s_feedback_updated & 2) ? s_rate_pitch.feedbackScale() : NAN,
            (s_feedback_updated & 4) ? s_rate_yaw.feedbackScale() : NAN};
}
static bool s_target_updated;
static control_trace::Controllers s_trace;
const control_trace::Controllers& controlTrace() { return s_trace; }

bool trackingTarget(rotation::Vector& target) {
    target = s_shaped_rate;
    return s_target_updated;
}

SROT_FLIGHT_IRAM void setMeasurement(rotation::Quaternion attitude, uint32_t gyroStampUs,
                    const rotation::Vector* filteredRates,
                    const icm_control_sample::RateSample* earlier, unsigned count) {
    s_trace = {};  // no target or PID output survives into a different tick
    s_attitude = attitude;
    s_gyro_stamp_us = gyroStampUs;
    s_feedback_updated = 0;
    s_rate_history_count = gyroStampUs && earlier ?
        min(count, icm_control_sample::historySize) : 0;
    for (unsigned i = 0; i < s_rate_history_count; ++i) s_rate_history[i] = earlier[i];
    s_target_updated = false;
    s_rate_filter_valid = gyroStampUs && filteredRates;
    if (s_rate_filter_valid) {
        s_filtered_rates[0] = filteredRates->x;
        s_filtered_rates[1] = filteredRates->y;
        s_filtered_rates[2] = filteredRates->z;
    }
}

void resetRateMeasurement() {
    s_rate_roll.resetMeasurement();
    s_rate_pitch.resetMeasurement();
    s_rate_yaw.resetMeasurement();
    s_rate_history_count = 0;
}

static float accelerationRad(float degrees) {
    return DEG2RAD * (degrees >= ATC_ACC_MIN && degrees <= ATC_ACC_MAX ? degrees : DEF_ATC_ACC_MAX);
}

SROT_FLIGHT_IRAM static rotation::Vector bodyAcceleration() {
    return {accelerationRad(g_params.atc_acc_roll), accelerationRad(g_params.atc_acc_pitch),
            accelerationRad(g_params.atc_acc_yaw)};
}

// How long the most constrained body axis needs for this rate change.
static float slewTime(rotation::Vector delta, rotation::Vector accel) {
    return fmaxf(fabsf(delta.x)/accel.x, fmaxf(fabsf(delta.y)/accel.y, fabsf(delta.z)/accel.z));
}

SROT_FLIGHT_IRAM static float closingRate(float error, float gain, float rateLimit, float accel) {
    const float distance = fabsf(error);
    const float gainSquared = gain*gain;
    const float linearRate = gain*error;
    float rate = linearRate;
    if (distance*gainSquared > accel) {
        // Meet the braking curve at the angle where the proportional law
        // first reaches the allowed deceleration. The offset matches both
        // the rate and its slope at the transition.
        const float transition = accel/gainSquared;
        rate = copysignf(sqrtf(accel*(2*distance-transition)), linearRate);
    }
    return constrain(rate, -rateLimit, rateLimit);
}
#endif

SROT_FLIGHT_IRAM static inline float updateRate(PID& pid, unsigned axis, float target, float rate, float dt,
                               float ffGain, float modelTorque = 0.f) {
#ifdef SROT_ICM_CONTROL
    if (s_rate_filter_valid) rate = s_filtered_rates[axis];
    if (!(s_feedback_updated & (1u << axis))) {
        for (unsigned i = 0; i < s_rate_history_count; ++i) {
            const auto& edge = s_rate_history[i];
            const float values[]{edge.rates.x, edge.rates.y, edge.rates.z};
            pid.observeMeasurement(values[axis], dt, edge.stamp_us);
        }
    }
    s_feedback_updated |= 1u << axis;
    s_trace.rates[axis] = target;
    s_trace.output[axis] = pid.update(target, rate, dt, modelTorque, s_gyro_stamp_us, ffGain);
    return s_trace.output[axis];
#else
    (void)axis;
    return pid.update(target, rate, dt, ffGain * target + modelTorque, s_gyro_stamp_us);
#endif
}

static void runRateControllers(rotation::Vector target, rotation::Vector feedback, float dt,
                               float& roll, float& pitch, float& yaw) {
    // Model torque follows the commanded body motion. A disturbance of the
    // same sign as the motion still sees the hull's natural drag and PID damping.
    const float rollModel = g_params.atc_drag_rll * target.x * fabsf(target.x)
                          + g_params.xc_yaw2rll * target.z;
    const float pitchModel = g_params.atc_drag_pit * target.y * fabsf(target.y)
                           + g_params.xc_yaw2pit * target.z;
    const float yawModel = g_params.atc_drag_yaw * target.z * fabsf(target.z);
    roll = updateRate(s_rate_roll, 0, target.x, feedback.x, dt, g_params.rat_rll_ff, rollModel);
    pitch = updateRate(s_rate_pitch, 1, target.y, feedback.y, dt, g_params.rat_pit_ff, pitchModel);
    s_rate_yaw.holdIntegrator(s_hold_yaw_integrator);
    s_hold_yaw_integrator = false;   // a request lasts one tick
    yaw = updateRate(s_rate_yaw, 2, target.z, feedback.z, dt, g_params.rat_yaw_ff, yawModel);
}

SROT_FLIGHT_IRAM void holdYawRateIntegratorThisTick() { s_hold_yaw_integrator = true; }

// Yaw heading-hold: when the yaw stick is centred we hold this captured heading.
static float s_yaw_target = 0.0f;
static bool  s_yaw_capture_pending = false;   // capture heading on next centred cycle
#ifdef SROT_ICM_CONTROL
static bool s_braking_for_heading = false;
static uint32_t s_yaw_release_us = 0, s_yaw_quiet_us = 0, s_yaw_previous_us = 0;
static uint32_t s_heading_held_us = 0;        // the gyro stamp of the last tick that held s_yaw_target

static void brakeBeforeHeading() {
    s_yaw_capture_pending = true;
    s_braking_for_heading = true;
    s_yaw_release_us = s_yaw_quiet_us = s_yaw_previous_us = 0;
}

static bool yawSettledForCapture(float measuredRate, float commandedRate) {
    if (!s_gyro_stamp_us) return false;
    if (!s_braking_for_heading) return true;
    if (!s_yaw_release_us) s_yaw_release_us = s_gyro_stamp_us;
    if (s_yaw_previous_us && s_gyro_stamp_us-s_yaw_previous_us > inertial::Attitude::gyroMaxAgeUs)
        s_yaw_quiet_us = 0;
    s_yaw_previous_us = s_gyro_stamp_us;
    if (fabsf(measuredRate) <= .10f && fabsf(commandedRate) <= .10f) {
        if (!s_yaw_quiet_us) s_yaw_quiet_us = s_gyro_stamp_us;
    } else {
        s_yaw_quiet_us = 0;
    }
    return (s_yaw_quiet_us && s_gyro_stamp_us-s_yaw_quiet_us >= 120000) ||
           (fabsf(commandedRate) <= .10f && s_gyro_stamp_us-s_yaw_release_us >= 1250000);
}
#endif

// Cubic stick expo: fine resolution near centre, full authority at the ends.
static float applyExpo(float x, float e) {
    e = constrain(e, 0.0f, 1.0f);
    return (1.0f - e) * x + e * x * x * x;
}

// Wrap an angle error to [-π, π]. Guards NaN (a NaN would spin the while-loops
// forever → task watchdog reboot).
static float wrapPi(float a) {
    if (!isfinite(a)) return 0.0f;
    // O(1) and bounded. The previous `while (a > PI) a -= 2*PI;` pair was
    // UNBOUNDED: above 2^28 rad, 2*PI is smaller than one ULP, so `a -= 2*PI`
    // is a no-op and the loop never terminates -- on the 500 Hz control task.
    // fmodf also avoids the rounding that repeated subtraction accumulates
    // (at 1e9 deg the old loop was off by 3.0 rad after 2.8e6 iterations).
    a = fmodf(a + (float)M_PI, 2.0f * (float)M_PI);
    if (a < 0.0f) a += 2.0f * (float)M_PI;
    return a - (float)M_PI;
}

SROT_FLIGHT_IRAM static void loadGains() {
    s_rate_roll.setGains(g_params.rat_rll_p, g_params.rat_rll_i, g_params.rat_rll_d);
    s_rate_pitch.setGains(g_params.rat_pit_p, g_params.rat_pit_i, g_params.rat_pit_d);
    s_rate_yaw.setGains(g_params.rat_yaw_p, g_params.rat_yaw_i, g_params.rat_yaw_d);
    // IMAX is normalized torque authority. Zero disables the integral contribution.
    s_rate_roll.setLimits(g_params.rat_rll_imax, 1.0f);
    s_rate_pitch.setLimits(g_params.rat_pit_imax, 1.0f);
    s_rate_yaw.setLimits(g_params.rat_yaw_imax, 1.0f);
    // Per-axis derivative and TARGET filtering. The target filter is new: without it a
    // stepped setpoint went straight into the proportional term, so every stick movement
    // and every controller handover arrived as a step the thrusters answered instantly.
    s_rate_roll.setFilters(g_params.rat_rll_fltd,  g_params.rat_rll_fltt);
    s_rate_pitch.setFilters(g_params.rat_pit_fltd, g_params.rat_pit_fltt);
    s_rate_yaw.setFilters(g_params.rat_yaw_fltd,   g_params.rat_yaw_fltt);
#ifdef SROT_ICM_CONTROL
    s_rate_roll.setFeedbackLimits(g_params.rat_rll_smax, g_params.rat_rll_pdmx);
    s_rate_pitch.setFeedbackLimits(g_params.rat_pit_smax, g_params.rat_pit_pdmx);
    s_rate_yaw.setFeedbackLimits(g_params.rat_yaw_smax, g_params.rat_yaw_pdmx);
#endif
}

#ifdef SROT_ICM_CONTROL
SROT_FLIGHT_IRAM static void commandRates(rotation::Vector target, rotation::Vector feedback, rotation::Vector accel, float dt,
                         float& roll, float& pitch, float& yaw) {
    const auto delta = target-s_shaped_rate;
    const float duration = slewTime(delta, accel);
    // Apply one fraction to the vector so a tilted yaw-only command stays
    // about local down throughout a ramp from rest.
    s_shaped_rate = duration > dt ? s_shaped_rate+delta*(dt/duration) : target;
    s_target_updated = true;
    runRateControllers(s_shaped_rate, feedback, dt, roll, pitch, yaw);
}

void AxisTurn::start(Axis axis, float angleRad, float rateRadS) {
    *this = {};
    bodyAxis_ = axis == Axis::Roll ? rotation::Vector{1,0,0}
              : axis == Axis::Pitch ? rotation::Vector{0,1,0} : rotation::Vector{0,0,1};
    target_ = angleRad;
    rate_ = isfinite(rateRadS) ? constrain(rateRadS, -MAX_ACRO_RATE, MAX_ACRO_RATE) : 0;
}

AxisTurn::Result AxisTurn::update(rotation::Vector bodyRates, float dt,
                                  float& roll, float& pitch, float& yaw) {
    roll = pitch = yaw = 0;
    const uint32_t stamp = s_gyro_stamp_us;
    const uint32_t interval = stamp-stamp_;
    if (!stamp || (stamp_ && interval > inertial::Attitude::gyroMaxAgeUs) ||
        !isfinite(bodyRates.x) || !isfinite(bodyRates.y) || !isfinite(bodyRates.z) ||
        !isfinite(dt) || dt <= 0 || !isfinite(rate_) || rate_ == 0 ||
        !isfinite(target_) || target_ <= 0) return Result::SENSOR_LOST;

    if (!stamp_) {
        worldAxis_ = bodyAxis_.z ? bodyAxis_ : s_attitude.rotate(bodyAxis_);
    }
    const auto axisInBody = s_attitude.inverse().rotate(worldAxis_);
    const float rate = copysignf(1.f,rate_)*bodyRates.dot(axisInBody);
    if (stamp != stamp_) {
        if (stamp_) travelled_ += (rate+previousRate_)*(.5e-6f*interval);
        stamp_ = stamp;
        previousRate_ = rate;
    }

    constexpr float angleTolerance = .01745329252f; // one degree
    constexpr float settleRate = .10f;
    constexpr float alignedCosine = .9961946981f; // five degrees
    constexpr float finalAngleGain = 3.f;
    constexpr float reverseRateLimit = .35f;
    const float remaining = target_-travelled_;
    const bool atTarget = fabsf(remaining) <= angleTolerance;
    const float alignment = bodyAxis_.dot(axisInBody);
    if (atTarget && alignment >= alignedCosine &&
        bodyRates.norm() <= settleRate && s_shaped_rate.norm() <= settleRate) {
        if (!settledSince_) settledSince_ = stamp;
        if (stamp-settledSince_ >= 150000) return Result::REACHED;
    } else {
        settledSince_ = 0;
    }

    const auto error = rotation::directionError(bodyAxis_, axisInBody);
    const auto accel = bodyAcceleration();
    const rotation::Vector align{
        closingRate(error.x,g_params.ang_rll_p,MAX_ACRO_RATE,accel.x),
        closingRate(error.y,g_params.ang_pit_p,MAX_ACRO_RATE,accel.y),
        closingRate(error.z,g_params.ang_yaw_p,MAX_ACRO_RATE,accel.z)};
    const float limit = remaining < 0 ? fminf(fabsf(rate_),reverseRateLimit) : fabsf(rate_);
    const float spin = atTarget ? 0 : copysignf(1.f,rate_)*
        closingRate(remaining,finalAngleGain,limit,accel.dot(bodyAxis_));
    loadGains();
    commandRates(align+bodyAxis_*(spin*constrain(alignment,0.f,1.f)),bodyRates,accel,dt,roll,pitch,yaw);
    return Result::RUNNING;
}
#endif

void reset() {
    s_rate_roll.reset();
    s_rate_pitch.reset();
    s_rate_yaw.reset();
#ifdef SROT_ICM_CONTROL
    s_shaped_rate = {};
    s_feedback_updated = 0;
    s_rate_history_count = 0;
    s_target_updated = false;
    s_braking_for_heading = false;
    s_yaw_release_us = s_yaw_quiet_us = s_yaw_previous_us = 0;
    s_heading_held_us = 0;
#endif
    s_yaw_capture_pending = true;
}

SROT_FLIGHT_IRAM void holdYaw(float yaw_rad) {
    if (!isfinite(yaw_rad)) return;      // a NaN target would poison the hold forever
    s_yaw_target = wrapPi(yaw_rad);
    s_yaw_capture_pending = false;       // an explicit target beats "capture on next cycle"
#ifdef SROT_ICM_CONTROL
    s_braking_for_heading = false;
    s_yaw_release_us = s_yaw_quiet_us = s_yaw_previous_us = 0;
#endif
}

float heldHeading() {
#ifdef SROT_ICM_CONTROL
    // A mode that does not hold a heading (ACRO, MANUAL, a roll) leaves the target behind: it goes stale.
    // Signed: the MAVLink task reads this too, and can catch a tick between the two stamps.
    if (!s_gyro_stamp_us || !s_heading_held_us ||
        int32_t(s_gyro_stamp_us - s_heading_held_us) > int32_t(inertial::Attitude::gyroMaxAgeUs)) return NAN;
#endif
    return s_yaw_capture_pending ? NAN : s_yaw_target;
}

#ifdef SROT_ICM_CONTROL
void handoff() { if (!isfinite(heldHeading())) brakeBeforeHeading(); }

float headingClosingRate(float error, float rateLimit) {
    if (!isfinite(error) || !(rateLimit > 0)) return 0;
    const float gain = g_params.ang_yaw_p > 0.0f ? g_params.ang_yaw_p : DEF_ANG_YAW_P;
    return closingRate(error, gain, rateLimit, accelerationRad(g_params.atc_acc_yaw));
}

float headingRate(rotation::Vector bodyRates) {
    return bodyRates.dot(s_attitude.inverse().rotate({0,0,1}));
}

SROT_FLIGHT_IRAM static void stabilizeQuaternion(float targetRoll, float targetPitch, float steeringRate,
                                float maximumYawRate, rotation::Vector gyro, float dt,
                                float& roll, float& pitch, float& yaw) {
    const auto down = s_attitude.inverse().rotate({0,0,1});
    const auto forward = s_attitude.rotate({1,0,0});
    const bool headingObservable = s_gyro_stamp_us && forward.x*forward.x+forward.y*forward.y >= .04f;
    const bool steering = isfinite(steeringRate);
    if (steering) {
        brakeBeforeHeading();
    } else if (s_yaw_capture_pending &&
               yawSettledForCapture(gyro.dot(down),s_shaped_rate.dot(down)) &&
               headingObservable) {
        holdYaw(atan2f(forward.y,forward.x));
    }

    s_trace.angle[0] = targetRoll;
    s_trace.angle[1] = targetPitch;
    // Heading is undefined during rate steering, braking or vertical attitude.
    s_trace.angle[2] = !steering && !s_yaw_capture_pending && headingObservable ? s_yaw_target : NAN;
    const auto target = rotation::Quaternion::fromEuler(targetRoll,targetPitch,s_yaw_target);
    const auto tilt = rotation::tiltError(s_attitude,target);
    const auto accel = bodyAcceleration();
    const rotation::Vector tiltRate{
        closingRate(tilt.x,g_params.ang_rll_p,MAX_ACRO_RATE,accel.x),
        closingRate(tilt.y,g_params.ang_pit_p,MAX_ACRO_RATE,accel.y),
        closingRate(tilt.z,g_params.ang_yaw_p,MAX_ACRO_RATE,accel.z)};
    float headingRate = steering ? steeringRate : 0;
    if (!steering && !s_yaw_capture_pending && headingObservable) {
        s_heading_held_us = s_gyro_stamp_us;
        const auto tiltStep = rotation::Quaternion::fromVector(tilt);
        const auto heading = ((s_attitude*tiltStep).inverse()*target).shortestVector();
        const float headingError = tiltStep.rotate(heading).dot(down);
        const float weight = constrain(1.f-tilt.norm()/1.57f, 0.f, 1.f);
        const float headingAccel = fminf(accel.z,1.f/slewTime(down, accel));
        headingRate = closingRate(headingError*weight,g_params.ang_yaw_p,maximumYawRate,headingAccel);
    }

    // Tilt feedback is perpendicular to local down even with unequal axis gains.
    // Pilot yaw and automatic heading rates act about local down in body coordinates.
    auto demand = tiltRate+down*(headingRate-tiltRate.dot(down));
    const float largest = fmaxf(fabsf(demand.x),fmaxf(fabsf(demand.y),fabsf(demand.z)));
    if (largest > MAX_ACRO_RATE) demand = demand*(MAX_ACRO_RATE/largest);
    commandRates(demand,gyro,accel,dt,roll,pitch,yaw);
}
#endif

SROT_FLIGHT_IRAM void stabilize(float stick_roll, float stick_pitch, float stick_yaw,
               float meas_roll, float meas_pitch, float meas_yaw,
               float gx, float gy, float gz, float dt,
               float& out_roll, float& out_pitch, float& out_yaw, float yaw_rate_target) {
    loadGains();
    const float expo = g_params.pilot_expo;

    // Outer angle loop (roll/pitch) with stick expo → desired body rate.
    float tgt_roll  = applyExpo(stick_roll,  expo) * MAX_LEAN_RAD;
    float tgt_pitch = applyExpo(stick_pitch, expo) * MAX_LEAN_RAD;
    // Yaw: fine rate-command when the stick is active (PILOT_YAW_RATE deg/s, expo);
    // when centred, HOLD the last heading (angle-P → rate, clamped to the same max)
    // so you can nudge a few °/s then lock heading.
    float max_yaw_rate = g_params.pilot_yaw_rate * DEG2RAD;
    if (!(isfinite(max_yaw_rate) && max_yaw_rate > 0.0f)) max_yaw_rate = MAX_YAW_RATE;
    float yaw_stick = applyExpo(stick_yaw, expo);
    const bool direct_yaw_rate = isfinite(yaw_rate_target);
    const bool steering = direct_yaw_rate || fabsf(yaw_stick) > 0.02f;
    const float steering_rate = direct_yaw_rate
        ? constrain(yaw_rate_target, -max_yaw_rate, max_yaw_rate)
        : yaw_stick * max_yaw_rate;
#ifdef SROT_ICM_CONTROL
    (void)meas_roll; (void)meas_pitch; (void)meas_yaw;
    stabilizeQuaternion(tgt_roll,tgt_pitch,steering ? steering_rate : NAN,max_yaw_rate,
                        {gx,gy,gz},dt,out_roll,out_pitch,out_yaw);
#else
    const float des_roll_rate  = (tgt_roll  - meas_roll)  * g_params.ang_rll_p;
    const float des_pitch_rate = (tgt_pitch - meas_pitch) * g_params.ang_pit_p;
    float des_yaw_rate;
    if (steering) {
        des_yaw_rate = steering_rate;
        s_yaw_target = meas_yaw;   // remember heading for when the stick releases
        s_yaw_capture_pending = false;
    } else {
        // Centred stick: capture the heading on the first cycle after mode entry so
        // hold engages immediately (not only after the pilot nudges yaw once).
        if (s_yaw_capture_pending) {
            s_yaw_target = meas_yaw;
            s_yaw_capture_pending = false;
        }
        float err = wrapPi(s_yaw_target - meas_yaw);
        des_yaw_rate = constrain(err * g_params.ang_yaw_p, -max_yaw_rate, max_yaw_rate);
    }

    // Inner rate loop → torque, with feedforward (crisper small commands).
    runRateControllers({des_roll_rate, des_pitch_rate, des_yaw_rate}, {gx,gy,gz}, dt,
                       out_roll, out_pitch, out_yaw);
#endif
}

void acro(float stick_roll, float stick_pitch, float stick_yaw,
          float gx, float gy, float gz, float dt,
          float& out_roll, float& out_pitch, float& out_yaw) {
    loadGains();
    const float expo = g_params.pilot_expo;
    float rr = applyExpo(stick_roll,  expo) * MAX_ACRO_RATE;
    float pr = applyExpo(stick_pitch, expo) * MAX_ACRO_RATE;
    float yr = applyExpo(stick_yaw,   expo) * MAX_ACRO_RATE;
#ifdef SROT_ICM_CONTROL
    commandRates({rr,pr,yr},{gx,gy,gz},bodyAcceleration(),dt,out_roll,out_pitch,out_yaw);
#else
    runRateControllers({rr,pr,yr}, {gx,gy,gz}, dt, out_roll, out_pitch, out_yaw);
#endif
}

void setAuthority(float roll, float pitch, float yaw, rotation::Vector requested) {
    s_rate_roll.setDirectionalAuthority(roll, requested.x);
    s_rate_pitch.setDirectionalAuthority(pitch, requested.y);
    s_rate_yaw.setDirectionalAuthority(yaw, requested.z);
}

float rateIntegral(int axis) {
    switch (axis) {
        case 0:  return s_rate_roll.integral();
        case 1:  return s_rate_pitch.integral();
        default: return s_rate_yaw.integral();
    }
}

void bleedRateIntegral(int axis, float amount) {
    switch (axis) {
        case 0:  s_rate_roll.bleedIntegral(amount);  break;
        case 1:  s_rate_pitch.bleedIntegral(amount); break;
        default: s_rate_yaw.bleedIntegral(amount);   break;
    }
}

float rateIntegralOutput(int axis) {
    switch (axis) {
        case 0:  return s_rate_roll.integralOutput();
        case 1:  return s_rate_pitch.integralOutput();
        default: return s_rate_yaw.integralOutput();
    }
}

float bleedRateIntegralOutput(int axis, float amount) {
    switch (axis) {
        case 0:  return s_rate_roll.bleedIntegralOutput(amount);
        case 1:  return s_rate_pitch.bleedIntegralOutput(amount);
        default: return s_rate_yaw.bleedIntegralOutput(amount);
    }
}

float rateAxis(int axis, float rate_cmd, float meas_rate, float dt) {
    loadGains();
    switch (axis) {
        case 0:  return updateRate(s_rate_roll, 0, rate_cmd, meas_rate, dt, 0);
        case 1:  return updateRate(s_rate_pitch, 1, rate_cmd, meas_rate, dt, 0);
        default: return updateRate(s_rate_yaw, 2, rate_cmd, meas_rate, dt, 0);
    }
}

}  // namespace attitude
