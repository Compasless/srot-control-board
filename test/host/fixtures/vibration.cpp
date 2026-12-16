// The vibration meter against signals whose answer is known.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "control/vibration.h"

int main() {
    constexpr float g = 9.80665f, dt = 1.0f / 200.0f, fs = 8 * g;
    // Still, gravity on z: no vibration, no clipping.
    vibration::Meter still(fs);
    for (int i = 0; i < 2000; ++i) still.add({0.0f, 0.0f, -g}, dt);
    assert(still.level(0) < 1e-4f && still.level(2) < 1e-4f && still.clipped(2) == 0);
    // A 30 Hz shake of 3 m/s^2 on x reads its RMS, 3/sqrt(2), within 10 %; y stays still.
    vibration::Meter shake(fs);
    for (int i = 0; i < 4000; ++i)
        shake.add({3.0f * sinf(2 * 3.14159265f * 30.0f * i * dt), 0.0f, -g}, dt);
    const float rms = 3.0f / sqrtf(2.0f);
    std::printf("30 Hz, 3 m/s^2: level %.3f (rms %.3f)\n", shake.level(0), rms);
    assert(fabsf(shake.level(0) - rms) < 0.1f * rms && shake.level(1) < 1e-4f);
    // A slow tilt (0.5 Hz, which is motion, not vibration) reads small.
    vibration::Meter tilt(fs);
    for (int i = 0; i < 4000; ++i)
        tilt.add({3.0f * sinf(2 * 3.14159265f * 0.5f * i * dt), 0.0f, -g}, dt);
    assert(tilt.level(0) < 0.15f * rms);
    // Clipping counts per axis.
    vibration::Meter clip(fs);
    for (int i = 0; i < 10; ++i) clip.add({fs, 0.0f, -g}, dt);
    assert(clip.clipped(0) == 10 && clip.clipped(1) == 0);
    // A NaN or a gap restarts the filters instead of poisoning them.
    shake.add({NAN, 0, 0}, dt);
    assert(std::isnan(shake.level(0)));
    shake.add({0, 0, -g}, dt);
    assert(shake.level(0) == 0.0f);
    std::printf("vibration: PASS\n");
    return 0;
}
