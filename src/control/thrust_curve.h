// =============================================================================
//  control/thrust_curve — thrust demand to throttle, with the pack's voltage
// =============================================================================
//  The model, ArduPilot's: a thruster given the fraction x of the full pack's
//  voltage makes the fraction (1 - expo) * x + expo * x^2 of its full thrust.
//  expo 0 is a thruster linear in voltage, 1 one that goes with its square.
//
//  A throttle is a duty, and the voltage the motor sees is duty times the pack.
//  So with the pack at the fraction v of full, the duty that makes the thrust t
//  is inverse(t) / v: the same x reaches the motor whatever the pack holds, and
//  the thrust with it. A pack too low to reach x gives duty 1 and less thrust
//  than asked, which reachable() reports.
//
//  Pure: <cmath> only, so test/native/ runs the lines the mixer runs.
// =============================================================================
#pragma once
#include <cmath>

namespace thrust_curve {

inline float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

// Thrust fraction made by the voltage fraction x.
inline float forward(float x, float expo) {
    expo = clamp01(expo); x = clamp01(x);
    return (1.0f - expo) * x + expo * x * x;
}

// Voltage fraction that makes the thrust fraction `thrust`.
inline float inverse(float thrust, float expo) {
    expo = clamp01(expo);
    if (expo < 0.001f) return thrust;   // linear
    return ((expo - 1.0f) +
            std::sqrt((1.0f - expo) * (1.0f - expo) + 4.0f * expo * thrust)) /
           (2.0f * expo);
}

// Duty for the thrust fraction `thrust` with the pack at `v` of full. `v` of 0
// or less means no usable voltage: the duty is then the curve's alone.
inline float dutyFor(float thrust, float expo, float v) {
    const float x = inverse(clamp01(thrust), expo);
    if (!(v > 0.0f)) return clamp01(x);
    return clamp01(x / v);
}

// The largest thrust fraction a pack at `v` of full can make.
inline float reachable(float expo, float v) {
    return (v > 0.0f) ? forward(v, expo) : 1.0f;
}

}  // namespace thrust_curve
