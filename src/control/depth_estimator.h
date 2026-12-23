#pragma once

#include <cmath>
#include <stdint.h>

namespace depth {

// Depth and vertical velocity from the Bar30 and the ICM's earth-down acceleration.
//
// Why: the depth loop's damping differentiated 20 Hz pressure. In the pool on
// 2026-12-15 that pressure carried ~0.8 cm of white noise (73 % of its power above
// 2 Hz, the same armed and disarmed), so DEPTH_D x rate was most of the depth
// output's sample-to-sample chatter and every vertical thruster buzzed with it.
// The accelerometer measures the same motion with no differentiation. A third-order
// complementary filter lets the accelerometer carry what moves fast and the
// pressure carry what is slow, and learns the accelerometer's bias from the
// pressure, so neither sensor's weakness reaches the loop.
//
// The error dynamics are (s + w)^3: gains 3w, 3w^2, w^3. Replayed on the
// 2026-12-15 trace at w = 3 rad/s: damping-term noise 0.0111 -> 0.0042, rate
// tracking error 0.056 -> 0.034 m/s, no added lag; depth for P as quiet as a 2 Hz
// low-pass with 30 % less lag (0.82 vs 1.17 cm in motion).
class Estimator {
public:
    // A sample older than this, or a gap longer, is not integrated: the estimate
    // stops being trusted until both sensors are continuous again.
    static constexpr uint32_t ACCEL_GAP_US = 20000;
    static constexpr uint32_t PRESSURE_GAP_MS = 150;  // three periods of the slower, 20 Hz profile
    static constexpr unsigned SETTLE_MS = 1000;       // of continuous pressure after a (re)start
    static constexpr float MAX_ACCEL = 6.0f;          // m/s^2: beyond this is a knock, not motion
    static constexpr float MAX_INNOVATION = .25f;     // m per pressure sample
    static constexpr float MAX_BIAS = 1.0f;           // m/s^2

    // Advance on one ICM sample. A zero stamp means no fresh sample this tick.
    void accel(uint32_t stampUs, float downAccel) {
        if (!stampUs || stampUs == accelStamp_) return;
        const uint32_t gap = stampUs - accelStamp_;
        const bool continuous = accelStamp_ && gap <= ACCEL_GAP_US;
        accelStamp_ = stampUs;
        if (!continuous || !std::isfinite(downAccel) || std::fabs(downAccel) > MAX_ACCEL) {
            accelOk_ = false;
            return;
        }
        accelOk_ = true;
        if (!init_) return;
        const float dt = gap * 1e-6f;
        const float a = downAccel - bias_;
        z_ += v_ * dt + .5f * a * dt * dt;
        v_ += a * dt;
    }

    // Correct on one pressure sample (positive down). A zero stamp withdraws it.
    void pressure(uint32_t stampMs, float depth, float omega) {
        if (!stampMs || !std::isfinite(depth) || !(omega > 0)) { restart(); return; }
        if (stampMs == pressureStamp_) return;
        const uint32_t gap = stampMs - pressureStamp_;
        const bool continuous = init_ && pressureStamp_ && gap <= PRESSURE_GAP_MS;
        pressureStamp_ = stampMs;
        if (!continuous) {
            // Seed from the measurement; keep the learnt bias, it is a sensor property.
            z_ = depth; v_ = 0; init_ = true; settled_ = 0;
            return;
        }
        const float dt = gap * 1e-3f;
        float e = depth - z_;
        if (e > MAX_INNOVATION) e = MAX_INNOVATION;
        if (e < -MAX_INNOVATION) e = -MAX_INNOVATION;
        z_ += 3.f * omega * e * dt;
        v_ += 3.f * omega * omega * e * dt;
        bias_ -= omega * omega * omega * e * dt;
        if (bias_ > MAX_BIAS) bias_ = MAX_BIAS;
        if (bias_ < -MAX_BIAS) bias_ = -MAX_BIAS;
        if (settled_ < SETTLE_MS) settled_ += gap;
    }

    // Usable this tick: both sensors continuous and the filter past its start.
    bool ready(uint32_t nowUs, uint32_t nowMs) const {
        return init_ && accelOk_ && settled_ >= SETTLE_MS &&
               nowUs - accelStamp_ <= ACCEL_GAP_US && nowMs - pressureStamp_ < PRESSURE_GAP_MS;
    }
    float depth() const { return z_; }
    float velocity() const { return v_; }   // positive down
    float bias() const { return bias_; }

    void restart() { init_ = false; settled_ = 0; pressureStamp_ = 0; }

private:
    uint32_t accelStamp_ = 0, pressureStamp_ = 0;
    bool init_ = false, accelOk_ = false;
    unsigned settled_ = 0;
    float z_ = 0, v_ = 0, bias_ = 0;
};

} // namespace depth
