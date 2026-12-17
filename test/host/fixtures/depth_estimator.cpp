// DEPTH_EST_W against the real depth controller: white pressure noise of the size
// measured in the pool on 2026-12-15 (0.8 cm, every sample), a real sinusoidal
// heave, an accelerometer with bias and thruster vibration, jittered sample times.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include "config.h"
#include "comms/params.h"
#include "control/depth_control.h"

Params g_params{};

struct Score { float rateErr, noiseOut, usedFrac; };

// The flight loop's own aid gate (task_control_loop.cpp), so a loop that withdraws the
// ICM's acceleration during a BNO tilt holdover fails here and not in the water.
static bool aidGate(bool imuOk, bool holdover) {
    struct { bool depth_ok, imu_ok; } in{true, imuOk};
    struct { bool holdover; } imu{holdover};
    (void)imu;
#include "depth_aid_gate.inc"
    return depthAidFresh;
}

// D = 1 exposes the damping term as heave; P = I = 0 so only the rate reaches the output.
static Score run(float omega, float noise, float bias, bool accelOn, bool holdovers = false) {
    g_params.depth_p = 0; g_params.depth_i = 0; g_params.depth_d = 1;
    g_params.depth_flte = 0; g_params.depth_slew = 0; g_params.depth_est_w = omega;
    std::mt19937 rng(7);
    std::normal_distribution<float> n01(0, 1);
    constexpr float dt = .002f, f = .5f, w = 6.2831853f * f, amp = .1f;   // 0.31 m/s peak
    const uint32_t start = 5000;
    uint32_t pStamp = 0, aStamp = 0, nextP = start, nextA = start;
    unsigned pi = 0;
    constexpr uint32_t periods[]{46, 50, 54, 50};
    float target, z = 1;
    double e2 = 0, o2 = 0; unsigned used = 0, n = 0;
    depth::reset(1);
    for (unsigned i = 0; i < 15000; ++i) {
        host_millis = start + i * 2;
        const float t = i * dt;
        const float truth = 1 + amp * sinf(w * t), vel = amp * w * cosf(w * t);
        if (host_millis >= nextP) { pStamp = millis(); nextP += periods[pi++ % 4]; z = truth + noise * n01(rng); }
        if (host_millis >= nextA) { aStamp = micros(); nextA += 2; }
        const float acc = -amp * w * w * sinf(w * t) + bias + .3f * n01(rng);
        depth::setPressureSampleStamp(pStamp);
        // A rocking hull pauses the BNO tilt reference about 0.6 s in every 2 (2026-12-15).
        const bool holdover = holdovers && std::fmod(t, 2.0f) < .6f;
        depth::setVerticalAcceleration(aidGate(accelOn, holdover) ? aStamp : 0, acc);
        depth::observe(z);
        const float out = depth::update(0, z, dt, target);
        if (i >= 5000) {           // after the bias has been learnt
            // out = D * rate (altitude frame: positive out ascends, damping a downward rate)
            const float err = out - vel;
            e2 += err * err; ++n;
            used += depth::estimatorInUse();
        }
    }
    // Still hull, same noise: what the thrusters would see.
    depth::reset(1);
    float prev = 0; unsigned m = 0;
    for (unsigned i = 0; i < 5000; ++i) {
        host_millis = 100000 + i * 2;
        if (host_millis >= nextP + 100000 - start) {}
        if (i % 25 == 0) { pStamp = millis(); z = 1 + noise * n01(rng); }
        aStamp = micros();
        depth::setPressureSampleStamp(pStamp);
        depth::setVerticalAcceleration(accelOn ? aStamp : 0, bias + .3f * n01(rng));
        depth::observe(z);
        const float out = depth::update(0, z, dt, target);
        if (i >= 1000) { o2 += (out - prev) * (out - prev); ++m; }
        prev = out;
    }
    return { float(std::sqrt(e2 / n)), float(std::sqrt(o2 / m)), float(used) / n };
}

// P only, still hull: the depth the P term sees.
static float pNoise(float omega) {
    g_params.depth_p = 1.2f; g_params.depth_i = 0; g_params.depth_d = 0;
    g_params.depth_flte = 0; g_params.depth_slew = 0; g_params.depth_est_w = omega;
    std::mt19937 rng(11); std::normal_distribution<float> n01(0, 1);
    float target, z = 1, prev = 0; double o2 = 0; unsigned m = 0; uint32_t pStamp = 0;
    depth::reset(1);
    for (unsigned i = 0; i < 5000; ++i) {
        host_millis = 300000 + i * 2;
        if (i % 25 == 0) { pStamp = millis(); z = 1 + .008f * n01(rng); }
        depth::setPressureSampleStamp(pStamp);
        depth::setVerticalAcceleration(micros(), .3f * n01(rng));
        depth::observe(z);
        const float out = depth::update(0, z, .002f, target);
        if (i >= 1000) { o2 += (out - prev) * (out - prev); ++m; }
        prev = out;
    }
    return float(std::sqrt(o2 / m));
}

int main() {
    const Score off = run(0, .008f, .15f, true);
    const Score est = run(3, .008f, .15f, true);
    const Score noAccel = run(3, .008f, .15f, false), offNoAccel = run(0, .008f, .15f, false);
    const Score clean = run(3, 0, 0, true), cleanOff = run(0, 0, 0, true);
    const Score held = run(3, .008f, .15f, true, true);
    setvbuf(stdout, nullptr, _IONBF, 0);
    std::printf("pressure only   rate rms %.4f m/s  still-hull output step rms %.5f\n", off.rateErr, off.noiseOut);
    std::printf("estimator w=3   rate rms %.4f m/s  still-hull output step rms %.5f  used %.2f\n", est.rateErr, est.noiseOut, est.usedFrac);
    std::printf("ICM absent      rate rms %.4f m/s  used %.2f\n", noAccel.rateErr, noAccel.usedFrac);
    std::printf("no noise        rate rms %.4f (pressure only %.4f)\n", clean.rateErr, cleanOff.rateErr);
    // The point: the pool noise no longer reaches the thrusters, and the rate is truer.
    assert(est.usedFrac > .99f);
    assert(est.noiseOut < .5f * off.noiseOut);
    assert(est.rateErr < .7f * off.rateErr);
    // A biased accelerometer is learnt, not integrated into a drifting rate.
    assert(est.rateErr < .05f);
    // Without the ICM it falls back to exactly the pressure path.
    assert(noAccel.usedFrac == 0);
    assert(std::fabs(noAccel.rateErr - offNoAccel.rateErr) < 1e-6f);
    // A tilt holdover keeps the estimator: no fall back to the noisy pressure rate.
    std::printf("BNO holdovers   rate rms %.4f m/s  used %.2f\n", held.rateErr, held.usedFrac);
    assert(held.usedFrac > .99f);
    assert(held.rateErr < 1.1f * est.rateErr);
    // Noise-free, it is no worse than the pressure derivative (which lags).
    assert(clean.rateErr <= cleanOff.rateErr);
    const float pRaw = pNoise(0), pEst = pNoise(3);
    std::printf("P term, still hull: output step rms %.5f raw -> %.5f estimated depth\n", pRaw, pEst);
    assert(pEst < .6f * pRaw);
    assert(DEF_DEPTH_EST_W == 3.0f);
    std::puts("depth_estimator ok");
}
