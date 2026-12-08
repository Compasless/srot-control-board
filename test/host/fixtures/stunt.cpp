#include <cassert>
#include <cmath>
#include <cstdio>
#include "comms/params.h"
#include "control/stunt.h"

Params g_params{};

static bool tick(StuntAxis axis, float rate) {
    float roll, pitch, yaw;
    return stunt::update(0, 0,
        axis == StuntAxis::ROLL ? rate : 0,
        axis == StuntAxis::PITCH ? rate : 0,
        axis == StuntAxis::YAW ? rate : 0,
        .01f, roll, pitch, yaw);
}

int main() {
    constexpr float rate = 1.5707963268f;
    for (StuntAxis axis : {StuntAxis::ROLL, StuntAxis::PITCH, StuntAxis::YAW}) {
        for (float sign : {-1.0f, 1.0f}) {
            stunt::start(axis, 360, sign * 90);
            for (int i = 0; i < 1200; ++i)
                assert(tick(axis, (i % 2 ? -sign : sign) * rate));
            assert(stunt::progress() < .001f);

            // Keep the signed deficit when the hull first turns the wrong way.
            for (int i = 0; i < 100; ++i) assert(tick(axis, -sign * rate));
            assert(stunt::progress() == 0);
            for (int i = 0; i < 100; ++i) assert(tick(axis, sign * rate));
            assert(stunt::progress() < .001f);
            for (int i = 0; i < 200; ++i) assert(tick(axis, sign * rate));
            assert(fabsf(stunt::progress() - .5f) < .001f);
            for (int i = 0; i < 100; ++i) assert(tick(axis, -sign * rate));
            assert(fabsf(stunt::progress() - .25f) < .001f);

            int remaining = 0;
            while (tick(axis, sign * rate)) assert(++remaining < 305);
            assert(remaining >= 298 && stunt::progress() == 1);
            stunt::abort();
            stunt::start(axis, 360, sign * 90);
            assert(stunt::progress() == 0);
        }
    }
    puts("stunt: net commanded rotation required across axes, directions and reversals");
}
