#pragma once

#include <stdint.h>
#include "control/rotation.h"

namespace attitude {
// A qualified motor harmonic may guide the gyro filter. Stale or out-of-band
// RPM fades back to the original signal.
class RpmNotch {
public:
    rotation::Vector update(rotation::Vector sample, uint32_t stamp, float hz) {
        if (stamp == stamp_) return output_;
        const uint32_t interval = stamp-stamp_;
        const bool continuous = stamp_ && interval >= 4000 && interval <= 6000;
        stamp_ = stamp;
        if (!continuous) {
            frequency_ = blend_ = 0;
            d1_ = d2_ = {};
            return output_ = sample;
        }
        const bool usable = std::isfinite(hz) && hz >= 8 && hz <= 70;
        const float dt = interval*1e-6f;
        if (usable)
            frequency_ = frequency_ ? rotation::moveToward(frequency_, hz, 60*dt) : hz;
        blend_ = rotation::moveToward(blend_, usable ? 1.f : 0.f, 8*dt);
        if (!frequency_) return output_ = sample;

        // 200 Hz acquisition, Q=3. Slew the centre before changing coefficients.
        const float omega = 6.28318530718f*frequency_/200;
        const float alpha = std::sin(omega)/6;
        const float b0 = 1/(1+alpha);
        const float b1 = -2*std::cos(omega)*b0;
        const float a2 = (1-alpha)*b0;
        const auto filtered = sample*b0 + d1_;
        d1_ = (sample-filtered)*b1 + d2_;
        d2_ = sample*b0-filtered*a2;
        return output_ = sample+(filtered-sample)*blend_;
    }

private:
    uint32_t stamp_ = 0;
    float frequency_ = 0, blend_ = 0;
    rotation::Vector d1_, d2_, output_;
};
} // namespace attitude
