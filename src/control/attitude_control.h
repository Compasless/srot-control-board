#pragma once

// =============================================================================
//  control/attitude_control — cascaded angle→rate attitude controller
//
//  Outer loop: angle error × ANG_*_P → desired body rate.
//  Inner loop: rate PID (RAT_*) → normalized torque demand (−1..1).
//  Gains are pulled live from g_params each update so QGC tuning takes effect.
// =============================================================================

#include <Arduino.h>
#include "control/rotation.h"
#ifdef SROT_ICM_CONTROL
#include "control_trace.h"
namespace icm_control_sample { struct RateSample; }
#endif

namespace attitude {

// Max pilot-commanded magnitudes.
constexpr float MAX_LEAN_RAD  = 0.6f;   // ~34° stabilize lean
constexpr float MAX_YAW_RATE  = 2.5f;   // rad/s yaw-rate command
constexpr float MAX_ACRO_RATE = 4.0f;   // rad/s per-axis acro rate

// Reset all integrators (call on (re)entry to a stabilized mode). Also arms a
// heading capture: the next centred-yaw cycle latches the current heading, so
// heading-hold engages immediately on arm / mode entry.
void reset();
#ifdef SROT_ICM_CONTROL
// P+D gain scale per axis. NaN indicates that the axis did not run this tick.
rotation::Vector rateFeedbackScale();
// Optional filtered rates and earlier unread gyro edges are copied for the PID.
void setMeasurement(rotation::Quaternion attitude, uint32_t gyroStampUs,
                    const rotation::Vector* filteredRates = nullptr,
                    const icm_control_sample::RateSample* earlier = nullptr, unsigned count = 0);
// Drop derivative and slew history across a sensor or filter restart.
void resetRateMeasurement();
// The rate command computed for the current control tick, before the PID target filter.
bool trackingTarget(rotation::Vector& target);
const control_trace::Controllers& controlTrace();
// Preserve the rate PIDs and shaped commands during an armed mode handoff, and the heading if
// one is being held: a change of mode is not a request to turn.
void handoff();
float headingRate(rotation::Vector bodyRates);
// The yaw rate that closes a heading error on the braking curve ATC_ACC_Y_MAX allows,
// the same law heading hold uses. A linear err * ATC_ANG_YAW_P asks to brake faster
// than the shaped rate can follow, and the hull carries past the target.
float headingClosingRate(float error, float rateLimit);

// A signed turn about a world axis captured from the selected body axis.
// Yaw uses local down so a yaw turn can also level the vehicle.
class AxisTurn {
public:
    enum class Axis { Roll, Pitch, Yaw };
    enum class Result { RUNNING, REACHED, SENSOR_LOST };

    void start(Axis axis, float angleRad, float rateRadS);
    Result update(rotation::Vector bodyRates, float dt, float& roll, float& pitch, float& yaw);
    float travelled() const { return travelled_; } // radians in the commanded direction

private:
    rotation::Vector bodyAxis_, worldAxis_;
    float rate_ = 0, target_ = 0, travelled_ = 0, previousRate_ = 0;
    uint32_t stamp_ = 0, settledSince_ = 0;
};
#endif

// Force the heading-hold target to an explicit absolute heading (rad) and engage the
// hold now. Used by AUTO to LOCK the heading a translate leg started with, and to
// settle a completed TURN on the heading that was actually commanded rather than
// wherever the completion threshold happened to stop. A subsequent yaw stick/demand
// still overrides this — the pilot (or a yaw command) always wins.
void holdYaw(float yaw_rad);
// The heading being held right now (rad), or NaN while the hull is being steered, is still braking
// a turn, or no heading was held in the last few ticks. A new move flies along this, not along
// wherever the last wave left the hull: each move used to lock the heading of the moment, and a
// run of ten walked 14 degrees off (simulated board, 2026-12-24).
float heldHeading();
// Hold the yaw rate integrator for the next rate update only (a board turn's cruise).
void holdYawRateIntegratorThisTick();

// STABILIZE: hold target roll/pitch angles (rad); yaw is fine rate-command when the
// stick is active and heading-hold when centred. Inputs: pilot roll/pitch/yaw sticks
// (−1..1); measured roll/pitch/yaw + body rates. Outputs torque demands (−1..1).
// A finite yaw-rate target is in rad/s and bypasses pilot stick expo. The ICM
// profile commands rotation about local down. The standard profile uses body yaw.
void stabilize(float stick_roll, float stick_pitch, float stick_yaw,
               float meas_roll, float meas_pitch, float meas_yaw,
               float gx, float gy, float gz, float dt,
               float& out_roll, float& out_pitch, float& out_yaw,
               float yaw_rate_target = NAN);

// ACRO: rate-only control. Sticks map to body-rate targets.
void acro(float stick_roll, float stick_pitch, float stick_yaw,
          float gx, float gy, float gz, float dt,
          float& out_roll, float& out_pitch, float& out_yaw);

// Direct rate loop for one axis (used by STUNT on its active axis).
// axis: 0=roll,1=pitch,2=yaw. rate_cmd in rad/s. Returns torque (−1..1).
float rateAxis(int axis, float rate_cmd, float meas_rate, float dt);

// Delivered fractions and the previous signed torque request in controller
// body coordinates. A cut axis may still unwind its integrator.
void setAuthority(float roll, float pitch, float yaw, rotation::Vector requested);

// Raw rate-PID integral for diagnostics (0=roll,1=pitch,2=yaw), in error*time.
float rateIntegral(int axis);

// Remove `amount` of accumulated rate-PID integrator on one axis (never past zero,
// never sign-flipping). The CoB auto-trim calls this after moving that effort into its
// own feedforward trim, so the effort is HANDED OVER rather than counted twice.
void bleedRateIntegral(int axis, float amount);

// CoB trim transfers normalized output effort, not the raw integral above.
// The bleed returns the signed amount actually removed, never crossing zero.
float rateIntegralOutput(int axis);
float bleedRateIntegralOutput(int axis, float amount);

}  // namespace attitude
