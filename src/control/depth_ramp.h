// =============================================================================
//  control/depth_ramp.h -- one control tick of the AUTO depth target
//
//  A depth move used to ramp its target at MOVE_DEPTH_RATE and stop dead at the goal.
//  On 2026-12-15 every dive's ramp finished while the buoyant hull was still about
//  14 cm above the target; the error charged the depth integrator, the hull then
//  plunged 5 to 17 cm past the goal and sat there while the integral bled off.
//
//  Two changes, each the way ArduPilot's position controller does it:
//   - a braked approach (MOVE_DEPTH_ACC): the target slows into the goal at a
//     constant deceleration instead of stopping dead;
//   - the target's own vertical speed is returned, so the depth loop can damp the
//     velocity ERROR instead of braking the descent it was asked for.
//  The plunge itself is the depth loop's (the cascade in depth_control.cpp).
// =============================================================================
#pragma once
#include <math.h>

namespace depth_ramp {

// target, goal: depth in metres, positive down. rate: the cruise speed of the
// target (m/s); accel: its deceleration into the goal (m/s^2, 0 = stop dead). rate_out: the target's speed this tick,
// m/s, positive down. Returns the new target. Not inlined: it runs once a tick and stays in
// flash, because the IRAM that movement::update lives in has no room for it.
__attribute__((noinline)) inline float step(float target, float goal, float rate, float accel,
                                            float dt, float& rate_out) {
    rate_out = 0.0f;
    if (!(dt > 0.0f) || !isfinite(target) || !isfinite(goal)) return isfinite(goal) ? goal : target;
    const float remaining = goal - target;
    float speed = fmaxf(0.0f, rate);
    if (accel > 0.0f) speed = fminf(speed, sqrtf(2.0f * accel * fabsf(remaining)));
    float next = target + copysignf(fminf(speed * dt, fabsf(remaining)), remaining);
    rate_out = (next - target) / dt;
    return next;
}

}  // namespace depth_ramp
