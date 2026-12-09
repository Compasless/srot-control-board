#pragma once

#include <stdint.h>
#include "control/rotation.h"
#include "thruster_link_proto.h"

namespace attitude {
// Evidence age covers the Pico's sample age, time since receipt, and serial transit.
inline float motorHarmonicHz(const tl_rpm_sample_t& sample, uint64_t receivedUs,
                             uint64_t nowUs, unsigned order, uint32_t transitUs) {
    constexpr uint32_t maxAgeUs = 50000;
    if (!receivedUs || nowUs < receivedUs || nowUs-receivedUs >= maxAgeUs ||
        sample.age_us >= maxAgeUs || transitUs >= maxAgeUs ||
        nowUs-receivedUs+sample.age_us+transitUs >= maxAgeUs ||
        (sample.flags & (TL_ST_RPM_VALID | TL_ST_REVERSING)) != TL_ST_RPM_VALID) return 0;
    return sample.magnitude*float(order)/60.f;
}

// A qualified motor harmonic may guide the gyro filter. Stale or out-of-band
// RPM fades back to the original signal.
class RpmNotch {
public:
    rotation::Vector update(rotation::Vector sample, uint32_t stamp, float hz) {
        if (stamp && stamp == stamp_) return output_;
        const uint32_t interval = stamp-stamp_;
        const bool continuous = stamp && stamp_ && interval >= 4000 && interval <= 6000;
        stamp_ = stamp;
        if (!continuous) {
            frequency_ = blend_ = 0;
            return output_ = sample;
        }
        const bool usable = std::isfinite(hz) && hz >= 8 && hz <= 70;
        constexpr float damping = 1.f/3; // Q=3
        const float dt = interval*1e-6f;
        if (usable && !frequency_) {
            frequency_ = hz;
            bandState_ = {};
            lowState_ = sample;
            previousSample_ = sample;
        } else if (usable) {
            frequency_ = rotation::moveToward(frequency_, hz, 60*dt);
        }
        const bool tracking = usable && std::fabs(frequency_-hz) <= hz*damping*.5f;
        blend_ = rotation::moveToward(blend_, tracking ? 1.f : 0.f, 8*dt);
        if (!frequency_ || (!usable && !blend_)) {
            frequency_ = 0;
            return output_ = sample;
        }

        // Trapezoidal state-variable notch. Use both input endpoints so an uneven
        // interval changes the whole integration step, including its starting state.
        const float g = std::tan(3.14159265359f*frequency_*dt);
        const float weight = g*(g+damping);
        const auto drive = sample+previousSample_-lowState_*2;
        const auto band = (bandState_*(1-weight)+drive*g)*(1/(1+weight));
        lowState_ = lowState_+(band+bandState_)*g;
        bandState_ = band;
        previousSample_ = sample;
        return output_ = sample-band*(damping*blend_);
    }

private:
    uint32_t stamp_ = 0;
    float frequency_ = 0, blend_ = 0;
    rotation::Vector bandState_, lowState_, previousSample_, output_;
};
} // namespace attitude
