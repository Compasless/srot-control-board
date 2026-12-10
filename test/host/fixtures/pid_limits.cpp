#include <cassert>
#include <cstdio>
#include "control/pid.h"
#include "control/attitude_control.h"
#include "control/depth_control.h"
#include "comms/params.h"

Params g_params{};
static void close(float actual, float expected) {
    assert(fabsf(actual - expected) < 2e-5f);
}

static void verifyPressureDamping() {
    g_params = Params{};
    g_params.depth_d = .2f;
    constexpr float tick = .002f;
    for (float sign : {-1.f, 1.f}) {
        host_millis = 0xfffffe60u;
        depth::reset(2);
        uint32_t sampleTime = millis();
        float target = 0, measured = 2;
        constexpr int intervals[]{40, 54, 62, 44};
        for (unsigned sample = 0; sample < 28; ++sample) {
            depth::setPressureSampleStamp(sampleTime);
            const float first = depth::update(0, measured, tick, target);
            assert(first*sign >= 0 && fabsf(first) <= .0401f);
            if (sample > 16) assert(fabsf(first-sign*.04f) < .0002f);
            const int interval = intervals[sample % 4];
            for (int held = 2; held < interval; held += 2) {
                host_millis = sampleTime + uint32_t(held);
                close(depth::update(0, measured, tick, target), first);
            }
            host_millis = sampleTime += interval;
            measured += sign*.2f*interval*.001f;
        }
        host_millis += 155;
        close(depth::update(0, measured, tick, target), 0);
        depth::setPressureSampleStamp(millis());
        close(depth::update(0, measured+.3f, tick, target), 0); // reseed without a spike
        host_millis += 50;
        depth::setPressureSampleStamp(millis());
        assert(depth::update(0, measured+.31f, tick, target) > 0);
        depth::setPressureSampleStamp(0);
        close(depth::update(0, measured, tick, target), 0); // unhealthy pressure
        host_millis += 50;
        depth::setPressureSampleStamp(millis());
        close(depth::update(0, measured+.28f, tick, target), 0);
        depth::setPressureSampleStamp(0);
        host_millis += 50;
        depth::setPressureSampleStamp(millis());
        close(depth::update(0, measured+.35f, tick, target), 0); // invalid between updates
    }
}

int main() {
    for (float sign : {-1.0f, 1.0f}) {
        for (float ki : {0.018f, 0.09f, 0.6f, 2.0f}) {
            PID pid;
            pid.setGains(0, ki, 0);
            pid.setLimits(.444f, 1);
            pid.setFilters(0, 0);
            for (int i = 0; i < 150000; ++i) pid.update(sign * .1f, 0, .002f);
            close(pid.integralOutput(), sign * .444f);
            close(ki * pid.integral(), pid.integralOutput());
            pid.setGains(0, ki * .5f, 0);
            close(pid.update(0, 0, .002f), sign * .444f);
            pid.setLimits(.2f, 1);
            close(pid.integralOutput(), sign * .2f);
            close(pid.bleedIntegralOutput(sign * .05f), sign * .05f);
            close(pid.integralOutput(), sign * .15f);
            const float raw = pid.integral();
            pid.bleedIntegral(fabsf(raw) * .5f);
            close(pid.integralOutput(), sign * .075f);
            assert(pid.bleedIntegralOutput(-sign) == 0);
            close(pid.bleedIntegralOutput(sign), sign * .075f);
            close(pid.integralOutput(), 0);
            pid.update(sign * .1f, 0, .1f);
            pid.setGains(0, 0, 0);
            close(pid.update(sign, 0, .1f), 0);
            close(pid.integral(), 0);
            pid.setGains(0, ki, 0);
            close(pid.update(0, 0, .002f), 0);
        }
        // Exercise the normal controller entry points with production Ki and IMAX.
        g_params = Params{};
        g_params.rat_rll_i = g_params.rat_pit_i = .09f;
        g_params.rat_yaw_i = .018f;
        g_params.rat_rll_imax = g_params.rat_pit_imax = .444f;
        g_params.rat_yaw_imax = .222f;
        g_params.depth_i = DEF_DEPTH_I;
        attitude::reset();
        depth::reset(1);
        float target;
        for (int i = 0; i < 150000; ++i) {
            for (int axis = 0; axis < 3; ++axis)
                attitude::rateAxis(axis, sign * .1f, 0, .002f);
            depth::update(0, 1 + sign * .1f, .002f, target);
        }
        close(attitude::rateIntegralOutput(0), sign * .444f);
        close(attitude::rateIntegralOutput(1), sign * .444f);
        close(attitude::rateIntegralOutput(2), sign * .222f);
        close(depth::integralOutput(), sign * DEF_DEPTH_I);
        g_params.depth_i = .025f;
        close(depth::update(0, 1, .002f, target), sign * .025f);
        g_params.depth_i = 0;
        close(depth::update(0, 1, .002f, target), 0);
        g_params.rat_rll_imax = g_params.rat_pit_imax = g_params.rat_yaw_imax = 0;
        for (int axis = 0; axis < 3; ++axis) {
            close(attitude::rateAxis(axis, sign, 0, .002f), 0);
            close(attitude::rateIntegralOutput(axis), 0);
        }
    }
    verifyPressureDamping();
    puts("pid_limits: output-unit limits, normal rate/depth entry points and timestamped pressure damping");
}
