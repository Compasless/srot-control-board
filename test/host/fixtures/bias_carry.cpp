// The learnt accelerometer bias survives the start of the next leg (arati-6xnn).
//
// The leg estimator learns the accelerometer's bias from the camera. start() of the next leg
// builds a fresh estimator, so the bias went back to zero (with its doubt back to 0.3 m/s2)
// at every leg. This test learns a 0.1 m/s2 offset over five seconds, starts a new leg the way
// fused_distance.h does, and checks that the next leg begins from the bias the last one learnt.
#include <cmath>
#include <cstdio>
#include "control/velocity_estimator.h"

using velocity_estimator::Estimator;

int main() {
    const float TRUE_BIAS = 0.10f;        // m/s2 the accelerometer reads with the hull still
    Estimator last;
    last.reset(0, 0.0f, 0.0f);
    uint64_t now = 0;
    for (int step = 1; step <= 500; ++step) {                 // 5 s at 100 Hz predictions
        now = uint64_t(step) * 10000u;
        last.predict(now, true, TRUE_BIAS, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 10 == 0) last.correct(now, 0.0f, 0.0f, 0.01f, 0.01f);   // camera: still
    }
    const float learnt = last.bias(false);
    int failures = 0;
    if (std::fabs(learnt - TRUE_BIAS) > 0.03f) {
        std::printf("  the first leg learnt bias %.3f, not %.2f: the test does not learn\n", learnt, TRUE_BIAS);
        ++failures;
    }

    // The next leg, as fused_distance.h start() builds it: configure, reset, then the carry.
    Estimator next;
    next.configure(last.config());
    next.reset(now + 10000u, 0.0f, 0.0f);
    next.carryBias(last, now + 10000u);
    const float carried = next.bias(false);
    if (std::fabs(carried - learnt) > 1e-6f) {
        std::printf("  the next leg starts with bias %.3f; the last leg learnt %.3f\n", carried, learnt);
        ++failures;
    }
    if (std::fabs(next.bias(true) - last.bias(true)) > 1e-6f) {
        std::printf("  the sway bias was not carried\n");
        ++failures;
    }
    // The first leg of a dive: the estimator before it never ran. It must still be able to learn.
    Estimator never, first;
    first.reset(0, 0.0f, 0.0f);
    first.carryBias(never, 0);
    for (int step = 1; step <= 500; ++step) {
        const uint64_t t = uint64_t(step) * 10000u;
        first.predict(t, true, TRUE_BIAS, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 10 == 0) first.correct(t, 0.0f, 0.0f, 0.01f, 0.01f);
    }
    if (std::fabs(first.bias(false) - TRUE_BIAS) > 0.03f) {
        std::printf("  a first leg learnt %.3f, not %.2f: it was sure of zero\n", first.bias(false), TRUE_BIAS);
        ++failures;
    }
    // A hold through a gap in the pictures: the other filter's speed is put in at every tick, then the camera speaks again and disagrees by a
    // swell's 0.1 m/s. The place is where the speeds say it went, and the first pictures after the gap may not move it by themselves.
    Estimator hold;
    hold.reset(0, 0.0f, 0.0f);
    uint64_t at = 0;
    for (int step = 1; step <= 400; ++step) {
        at = uint64_t(step) * 10000u;
        hold.predict(at, true, TRUE_BIAS, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 90 == 0) hold.correct(at, 0.0f, 0.0f, 0.0004f, 0.0004f);
        if (step > 370) hold.carry(0.0f, 0.0f, 0.005f);
    }
    float jumped = 0.0f;
    for (int step = 1; step <= 20; ++step) {
        at += 10000u;
        hold.predict(at, true, TRUE_BIAS, 0.0f, 0.0f, 0.0f, 0.0f);
        const float before = hold.displacement(false);
        hold.correct(at, 0.1f, 0.0f, 0.0004f, 0.0004f);
        jumped = std::fmax(jumped, std::fabs(hold.displacement(false) - before));
    }
    if (jumped > 0.01f || !(hold.displacementSigma(false) > 0.001f)) {
        std::printf("  a picture after a gap moved the held place by %.3f m, known to %.3f\n", jumped, hold.displacementSigma(false));
        ++failures;
    }
    // And the other way about: ten seconds on a speed that is 3 cm/s wrong, its doubt growing to that. The pictures come back and say how wrong it
    // was, so the place gives back most of the 15 cm it drifted. With no link between the two it kept all of it (simulated lines, 2026-12-28).
    Estimator dark;
    dark.reset(0, 0.0f, 0.0f);
    uint64_t t_us = 0;
    for (int step = 1; step <= 1400; ++step) {
        t_us = uint64_t(step) * 10000u;
        dark.predict(t_us, true, TRUE_BIAS, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step <= 400) { if (step % 10 == 0) dark.correct(t_us, 0.0f, 0.0f, 0.0004f, 0.0004f); if (step == 400) dark.zeroDisplacement(); continue; }
        const float wrong = 0.03f * float(step - 400) / 1000.0f;
        dark.carry(wrong, 0.0f, std::fmax(wrong, 0.003f));
    }
    const float drifted = dark.displacement(false);
    for (int step = 1; step <= 100; ++step) {
        t_us += 10000u;
        dark.predict(t_us, true, TRUE_BIAS, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 7 == 0) dark.correct(t_us, 0.0f, 0.0f, 0.0004f, 0.0004f);
    }
    if (std::fabs(drifted - 0.15f) > 0.02f || std::fabs(dark.displacement(false)) > 0.05f) {
        std::printf("  ten seconds in the dark drifted %.3f m, and %.3f of it was kept after the pictures came back\n", drifted, dark.displacement(false));
        ++failures;
    }
    if (failures) { std::printf("bias_carry: FAIL\n"); return 1; }
    std::printf("bias_carry: PASS (learnt %.3f m/s2 in leg one; leg two starts from %.3f)\n", learnt, carried);
    return 0;
}
