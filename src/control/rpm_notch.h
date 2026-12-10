#pragma once

#include <stddef.h>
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
        (sample.flags & (TL_ST_RPM_VALID | TL_ST_REVERSING | TL_ST_STARTING)) != TL_ST_RPM_VALID) return 0;
    return sample.magnitude*float(order)/60.f;
}

// A qualified motor harmonic may guide the gyro filter. Stale or out-of-band
// RPM fades back to the original signal.
class RpmNotch {
public:
    static constexpr float minHz = 8.f;
    static constexpr float maxHz = 70.f;

    static bool inBand(float hz) { return std::isfinite(hz) && hz >= minHz && hz <= maxHz; }
    bool active() const { return blend_ > 0; }
    bool tracking() const { return blend_ == 1; }

    rotation::Vector update(rotation::Vector sample, uint32_t stamp, float hz, float damping = 1.f/3) {
        if (stamp && stamp == stamp_) return output_;
        const uint32_t interval = stamp-stamp_;
        // Allow the observed timestamp jitter and one short missed gyro slot.
        constexpr uint32_t minIntervalUs = 1500, maxIntervalUs = 12000;
        const bool continuous = stamp && stamp_ && interval >= minIntervalUs && interval <= maxIntervalUs;
        stamp_ = stamp;
        if (!continuous) {
            frequency_ = blend_ = 0;
            return output_ = sample;
        }
        const bool usable = inBand(hz);
        const float dt = interval*1e-6f;
        if (usable && !frequency_) {
            frequency_ = hz;
            bandState_ = {};
            lowState_ = sample;
            previousSample_ = sample;
        } else if (usable) {
            frequency_ = rotation::moveToward(frequency_, hz, 60*dt);
        }
        // Near the interval's Nyquist limit, the prewarp tangent grows
        // rapidly. Restart this section from a fresh sample when its centre
        // exceeds 94% of that limit. Other sections can still use this edge.
        if (frequency_*dt >= .47f) {
            frequency_ = blend_ = 0;
            return output_ = sample;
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

struct NotchSource {
    unsigned motor; // 1-based output channel
    unsigned order;
};

template<size_t N>
constexpr bool uniqueNotchSource(const NotchSource (&sources)[N], size_t index, size_t prior = 0) {
    return prior == index ||
           ((sources[index].motor != sources[prior].motor ||
             sources[index].order != sources[prior].order) &&
            uniqueNotchSource(sources, index, prior + 1));
}

template<size_t N>
constexpr bool validNotchSources(const NotchSource (&sources)[N], size_t i = 0) {
    return N >= 1 && N <= 4 &&
           (i == N || (sources[i].motor >= 1 && sources[i].motor <= TL_NUM_THRUSTERS &&
                       sources[i].order >= 1 && sources[i].order <= 5 &&
                       uniqueNotchSource(sources, i) && validNotchSources(sources, i + 1)));
}

// Fixed source order keeps each section's state with its motor and harmonic.
// Nearby centres fade to one section so a shared line doesn't pile up phase lag.
template<size_t N>
class RpmNotchBank {
public:
    // Low nibble: sections contributing to the output. High nibble: sections
    // fully blended in and tracking a fresh, in-band centre.
    uint8_t filterStatus() const { return filterStatus_; }

    rotation::Vector update(rotation::Vector sample, uint32_t stamp, const float (&hz)[N]) {
        if (stamp && stamp == stamp_) return output_;
        stamp_ = stamp;
        filterStatus_ = 0;
        constexpr float damping = N == 1 ? 1.f/3 : .2f; // Q=3 single, Q=5 in a bank
        float selected[N]{};
        for (size_t i = 0; i < N; ++i) {
            const bool usable = RpmNotch::inBand(hz[i]);
            if (usable) {
                selected[i] = hz[i];
                for (size_t j = 0; j < i; ++j) {
                    if (!selected[j]) continue;
                    const float separation = std::fabs(selected[j] - hz[i]);
                    const float overlap = damping*.5f*std::fmin(selected[j], hz[i]);
                    // A little hysteresis avoids repeated enable/disable at the boundary.
                    if (separation <= overlap*(merged_[i] ? 1.35f : 1.f)) {
                        selected[i] = 0;
                        break;
                    }
                }
            }
            merged_[i] = usable && !selected[i];
            sample = stages_[i].update(sample, stamp, selected[i], damping);
            if (stages_[i].active()) filterStatus_ |= 1u << i;
            if (stages_[i].tracking()) filterStatus_ |= 1u << (4+i);
        }
        return output_ = sample;
    }
private:
    RpmNotch stages_[N]{};
    bool merged_[N]{};
    uint8_t filterStatus_ = 0;
    uint32_t stamp_ = 0;
    rotation::Vector output_;
};
} // namespace attitude
