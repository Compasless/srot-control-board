#pragma once
// Vibration and accelerometer clipping, measured on the board and sent over MAVLink as
// VIBRATION (241), the way ArduPilot reports it. The vehicle has no SD card holder, so
// this is the only place the thrusters' shaking is ever seen.
//
// Method (ArduPilot's): a 5 Hz low-pass of each accelerometer axis is the floor; the
// vibration is the square root of a 2 Hz low-pass of the squared deviation from it, in
// m/s^2. A sample within 1 % of full scale on any axis counts as clipped, per axis.
#include <math.h>
#include <stdint.h>
#include "control/rotation.h"

namespace vibration {

constexpr float FLOOR_HZ = 5.0f;
constexpr float VIBE_HZ = 2.0f;

class Meter {
public:
    explicit Meter(float full_scale) : clip_(0.99f * full_scale) {}

    // One accelerometer sample (m/s^2, sensor axes) dt seconds after the last.
    void add(const rotation::Vector& a, float dt) {
        if (!(dt > 0.0f) || dt > 0.1f || !isfinite(a.x) || !isfinite(a.y) || !isfinite(a.z)) {
            ready_ = false;   // a gap or a bad sample restarts the filters
            return;
        }
        const float v[3] = {a.x, a.y, a.z};
        const float kf = alpha(FLOOR_HZ, dt), kv = alpha(VIBE_HZ, dt);
        for (int i = 0; i < 3; ++i) {
            if (fabsf(v[i]) >= clip_) ++clip_count_[i];
            if (!ready_) { floor_[i] = v[i]; sq_[i] = 0.0f; continue; }
            floor_[i] += kf * (v[i] - floor_[i]);
            const float d = v[i] - floor_[i];
            sq_[i] += kv * (d * d - sq_[i]);
        }
        ready_ = true;
    }

    float level(int axis) const { return ready_ ? sqrtf(sq_[axis]) : NAN; }
    uint32_t clipped(int axis) const { return clip_count_[axis]; }

private:
    static float alpha(float hz, float dt) {
        const float rc = 1.0f / (2.0f * 3.14159265f * hz);
        return dt / (rc + dt);
    }
    float clip_;
    float floor_[3] = {}, sq_[3] = {};
    uint32_t clip_count_[3] = {};
    bool ready_ = false;
};

}  // namespace vibration
