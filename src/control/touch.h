#pragma once
// =============================================================================
//  control/touch — did the hull run into what it was sent into?
//
//  A hull that meets a pole loses speed at once, which water never does to it. Its
//  accelerometer says so in a fifth of a second: the pull of the last WINDOW_S against
//  what it was over the BEFORE_S before.
//
//  By itself that proves little. In 878 s of real swimming (Arati, 15 and 18 December 2026)
//  the pull fell by LOST_MPS 99 times, with nothing near but a thruster starting or a wave.
//  So it counts only while the hull should be touching (target_leg.h asks), which is about a
//  second: one time in ten chance would say yes there, and a mission is told a jolt, not a score.
// =============================================================================
#include <cmath>

namespace touch {

class Jolt {
public:
    static constexpr float WINDOW_S = 0.2f, BEFORE_S = 1.0f;
    static constexpr float LOST_MPS = 0.10f;        // 0.16 against a stiff pole at 0.5 m/s (simulated board, 40 of 40)
    void clear() { n_ = next_ = 0; since_ = 0; sum_ = 0; most_ = 0; }
    // Every tick: the hull's own acceleration ahead, gravity taken out, m/s^2.
    void add(float ahead, float dt) {
        if (!std::isfinite(ahead) || !(dt > 0.0f)) return;
        sum_ += ahead * dt;
        since_ += dt;
        if (since_ < STEP_S) return;
        kept_[next_] = {sum_, since_};
        next_ = (next_ + 1) % KEPT;
        if (n_ < KEPT) ++n_;
        sum_ = since_ = 0;
        const float lost = now();
        if (lost > most_) most_ = lost;
    }
    // m/s lost in the last WINDOW_S that the second before does not explain; 0 before there is enough.
    float now() const {
        if (n_ < KEPT) return 0.0f;
        float late = 0, late_s = 0, was = 0, was_s = 0;
        for (unsigned i = 0; i < KEPT; ++i) {
            const Step& s = kept_[(next_ + KEPT - 1 - i) % KEPT];
            if (i < LATE) { late += s.v; late_s += s.s; } else { was += s.v; was_s += s.s; }
        }
        return was / was_s * late_s - late;
    }
    // The most lost since `watch` was called: the window in which a touch would be one.
    void watch() { most_ = 0; }
    float most() const { return most_; }
    bool felt() const { return most_ >= LOST_MPS; }

private:
    static constexpr float STEP_S = 0.02f;
    static constexpr unsigned LATE = 10, KEPT = 60;          // WINDOW_S and BEFORE_S in steps
    struct Step { float v, s; };
    Step kept_[KEPT]{};
    unsigned n_ = 0, next_ = 0;
    float sum_ = 0, since_ = 0, most_ = 0;
};

}  // namespace touch
