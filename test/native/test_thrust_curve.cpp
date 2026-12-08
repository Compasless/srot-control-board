// The thrust a demand makes must not depend on what the pack holds (#30).
//
// Truth is the model itself: the voltage a motor sees is duty times the pack, and
// thrust_curve::forward says what that voltage makes. So for every demand a pack
// can still deliver, forward(duty * v) has to be the demand, at every v.
#include "control/thrust_curve.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

using namespace thrust_curve;

// The law this replaced, kept to show what it did.
static float oldDuty(float t, float expo, float v) {
    const float lift_max = v * (1.0f - expo) + expo * v * v;
    return clamp01(inverse(clamp01(t * lift_max), expo) / v);
}

int main() {
    const float expos[] = {0.0f, 0.65f, 1.0f};
    const float packs[] = {1.0f, 0.9f, 0.8f, 0.75f};
    float worst = 0.0f;
    for (float e : expos) {
        // forward and inverse are each other's inverse.
        for (float x = 0.0f; x <= 1.0f; x += 0.05f)
            assert(std::fabs(inverse(forward(x, e), e) - x) < 1e-4f);
        for (float v : packs) {
            for (float t = 0.02f; t <= 1.0f; t += 0.02f) {
                const float duty = dutyFor(t, e, v);
                const float made = forward(duty * v, e);
                if (t <= reachable(e, v)) {
                    worst = std::fmax(worst, std::fabs(made - t));
                    assert(std::fabs(made - t) < 1e-4f);
                } else {
                    // Past what the pack can give: everything it has, and no more.
                    assert(duty == 1.0f && std::fabs(made - reachable(e, v)) < 1e-5f);
                }
            }
        }
        // No usable voltage: the curve alone.
        assert(std::fabs(dutyFor(0.25f, e, 0.0f) - inverse(0.25f, e)) < 1e-6f);
    }
    std::printf("thrust made against thrust asked, three curves, packs 100 to 75 %%: worst %.6f\n", worst);

    // What the old law did with a quarter demand on a pack at 75 %.
    for (float e : {0.65f, 1.0f}) {
        const float made_old = forward(oldDuty(0.25f, e, 0.75f) * 0.75f, e);
        const float made_new = forward(dutyFor(0.25f, e, 0.75f) * 0.75f, e);
        std::printf("expo %.2f, demand 0.25, pack 75 %%: old law made %.3f, this makes %.3f\n",
                    e, made_old, made_new);
        assert(made_old < 0.20f && std::fabs(made_new - 0.25f) < 1e-4f);
    }
    // The duty rises as the pack drains; the old law's fell or stood still.
    assert(dutyFor(0.25f, 0.65f, 0.75f) > dutyFor(0.25f, 0.65f, 1.0f));
    assert(oldDuty(0.25f, 0.65f, 0.75f) <= oldDuty(0.25f, 0.65f, 1.0f));
    return 0;
}
