#pragma once

#include <cmath>
#include <stdint.h>
#include "config.h"

namespace depth {

// Complements the delayed pressure-derived rate with a bounded contribution
// from gravity-compensated, earth-down acceleration. The pressure derivative
// supplies the steady rate and still determines whether damping is available.
class RateAid {
public:
    float update(uint32_t nowUs, uint32_t stampUs, float downAccel,
                 float pressureRate, float pressureRateRc) {
        const uint32_t elapsedUs = nowUs-lastUpdateUs_;
        if (lastUpdateUs_ && elapsedUs >= 50000u) *this = {};
        const float loopDt = lastUpdateUs_ ? elapsedUs*1e-6f : .002f;
        lastUpdateUs_ = nowUs;
        if (!stampUs || nowUs-stampUs >= ICM_GYRO_FRESHNESS_US ||
            !std::isfinite(downAccel) || std::fabs(downAccel) > 6.0f) {
            lastSampleUs_ = 0;
            accel_ = 0;
            correction_ *= .025f/(.025f+loopDt);
        } else if (stampUs != lastSampleUs_) {
            const uint32_t gapUs = stampUs-lastSampleUs_;
            const bool continuous = lastSampleUs_ && gapUs <= ICM_GYRO_FRESHNESS_US;
            lastSampleUs_ = stampUs;
            if (continuous) {
                const float dt = gapUs*1e-6f;
                accel_ += dt/(.022f+dt)*(downAccel-accel_);
                // Learn offsets only during quiet vertical motion. Learning
                // sustained thrust as bias would oppose the next correction.
                if (std::fabs(pressureRate) < .065f && std::fabs(accel_) < .20f) {
                    bias_ += dt/(1.2f+dt)*(accel_-bias_);
                }
                // Match the pressure rate filter's time constant. The
                // additional nominal 50 ms of lead offsets differencing and
                // holding sensor samples at about 20 Hz.
                const float accelGain = pressureRateRc + .05f;
                constexpr float maxCorrection = .17f; // m/s
                const float reference = accelGain*(accel_-bias_);
                const float bounded = std::fmax(-maxCorrection, std::fmin(maxCorrection, reference));
                correction_ += dt/(pressureRateRc+dt)*(bounded-correction_);
            } else {
                accel_ = 0;
                correction_ *= .025f/(.025f+loopDt);
            }
        }
        return correction_;
    }

private:
    uint32_t lastUpdateUs_ = 0, lastSampleUs_ = 0;
    float accel_ = 0, bias_ = 0, correction_ = 0;
};

} // namespace depth
