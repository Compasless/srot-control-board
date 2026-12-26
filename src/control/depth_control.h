#pragma once

// =============================================================================
//  control/depth_control — barometric depth-hold (heave) controller
//
//  Pilot throttle stick commands a climb rate that moves the depth target; when
//  centred, the target latches and the PID holds depth. Output is a heave demand
//  (−1..1) fed to the mixer's throttle axis.
// =============================================================================

#include <Arduino.h>

namespace depth {

constexpr float MAX_CLIMB_MS = 0.5f;   // m/s at full stick

// Latch the depth target to the current depth (call on entry to DEPTH_HOLD).
void reset(float current_depth);

// Supply the Bar30 receipt timestamp associated with the depth passed to
// update(). A zero stamp withdraws derivative feedback.
void setPressureSampleStamp(uint32_t stamp_ms);
#ifdef SROT_ICM_CONTROL
// Positive-down, gravity-compensated acceleration from the same ICM sample
// as the attitude. A zero stamp withdraws the inertial contribution.
void setVerticalAcceleration(uint32_t stamp_us, float down_accel);
// Feed the depth estimator the depth of this tick (after setPressureSampleStamp and
// setVerticalAcceleration). Call every tick, armed or not.
void observe(float meas_depth);
// Whether the last update() used the fused estimate (DEPTH_EST_W), and its state.
bool estimatorInUse();
float estimatedVelocity();   // m/s, positive down
float estimatedDepth();
#endif

// One step. stick_throttle −1..1 (up = ascend). Returns heave demand −1..1 and
// writes the current target depth to target_out.
float update(float stick_throttle, float meas_depth, float dt, float& target_out);

// SURFACE, one step. The target rises to SURFACE_PAST_M above zero at SURFACE_ASCENT_M_S instead of
// stepping there, so the heave demand stays clear of saturation and the attitude keeps
// its thrust. Shallower than FS_SURFACE_DEPTH_M, once it has risen no further for
// SURFACE_TOP_MS, it is held SURFACE_UNDER_M under its shallowest: a hull that floats needs
// no thrust for that (pushing would only draw air into the tunnels and drain the pack), and
// a heavy one does not sink again.
float surface(float meas_depth, float dt);

// Directly set the held depth target (used by PATTERN headroom moves).
// rate_m_s: the target's own speed this tick (positive down), for the damping term.
void setTarget(float depth_m, float rate_m_s = 0.0f);
float target();

// Depth-PID integrator state (for CoB vertical auto-trim).
// The fraction delivered last tick and the signed heave request (up positive).
void  setAuthority(float delivered, float requested);
float integral();
// The learned hold trim (heave output, positive ascends): DEPTH_TRIM until a still hold
// in the cascade teaches it.
float holdTrim();

// Read the depth loop's SIGN with the vehicle disarmed and nothing spinning. Runs the same
// PID class over the same error expression against a separate instance (so the flight
// integrator is never wound up while disarmed). See the long note in the .cpp — the
// documented "hand-move the vehicle" check only works in water, which is why this loop went
// so long unverified. Published as DEPTH_CMD.
float preview(float meas_depth, float tgt);

// Last error / output of the REAL controller, so the water test can confirm the armed loop
// agrees with what preview() showed on the bench. Published as DEPTH_ERR / DEPTH_OUT.
float lastError();
float lastOutput();
#ifdef SROT_ICM_CONTROL
void beginControlTick();
bool updatedThisTick();
#endif

// True only while lastError()/lastOutput() describe a controller that is ACTUALLY RUNNING.
// False when disarmed, when armed in a mode that does not use the depth loop, and after a
// reset() until the loop runs again. Callers MUST gate on this before publishing or acting
// on those two values -- they are otherwise a frozen register that looks live.
bool outputFresh();

// Remove `amount` of accumulated integrator (never past zero, never sign-flipping).
// The CoB auto-trim calls this after transferring that effort into its own feedforward
// trim, so the effort is HANDED OVER rather than duplicated.
void bleedIntegral(float amount);

// Integral contribution and transfer in normalized heave-output units.
float integralOutput();
float bleedIntegralOutput(float amount);

}  // namespace depth
