#include <cstdio>
#include <cassert>
#include "comms/params.h"
#include "control/attitude_control.h"
#include "control/depth_control.h"
#include "control/feedforward.h"
Params g_params{};
static void close(float a, float b) { assert(fabsf(a-b) < 2e-6f); }
int main() {
    // Synthetic gains exercise units and clamp behavior; these are not hull tuning.
    const float kis[] = {0.0f, 0.1f, 1.0f, 2.0f};
    const float signs[] = {-1.0f, 1.0f};
    for (float ki: kis) for (float sign: signs) for (float limit: {0.001f, 0.3f}) {
        g_params = Params{};
        g_params.rat_rll_i = g_params.rat_pit_i = g_params.depth_i = ki;
        g_params.rat_rll_imax = g_params.rat_pit_imax = 1.0f;
        g_params.trim_en = 1; g_params.trim_leak = 0.25f; g_params.trim_max = limit;
        attitude::reset(); depth::reset(1.0f); feedforward::reset();
        float target;
        for (int i=0; i<10; ++i) {
            attitude::rateAxis(0, sign * 0.1f, 0, 0.01f);
            attitude::rateAxis(1, -sign * 0.1f, 0, 0.01f);
            depth::update(0, 1.0f + sign * 0.1f, 0.01f, target);
        }
        const float initial_r = ki * attitude::rateIntegral(0);
        const float initial_p = ki * attitude::rateIntegral(1);
        const float initial_t = ki * depth::integral();
        for (int i=0; i<40; ++i) {
            // Real current-cycle PID outputs; zero new error isolates the transfer.
            float r=attitude::rateAxis(0,0,0,.01f), p=attitude::rateAxis(1,0,0,.01f);
            float t=depth::update(0,1,.01f,target), y=0;
            feedforward::apply(r,p,y,t,0,0,0,FlightMode::DEPTH_HOLD,true);
            close(r,initial_r); close(p,initial_p); close(t,initial_t);
            float tr=0,tp=0,tt=0,ty=0;
            feedforward::apply(tr,tp,ty,tt,0,0,0,FlightMode::DEPTH_HOLD,false);
            assert(fabsf(tr) <= limit+2e-6f && fabsf(tp) <= limit+2e-6f && fabsf(tt) <= limit+2e-6f);
            close(ki*attitude::rateIntegral(0)+tr,initial_r);
            close(ki*attitude::rateIntegral(1)+tp,initial_p);
            close(ki*depth::integral()+tt,initial_t);
        }
        // Disabling learning keeps the existing trim and total effort stable.
        g_params.trim_en=0;
        float r=attitude::rateAxis(0,0,0,.01f),p=attitude::rateAxis(1,0,0,.01f);
        float t=depth::update(0,1,.01f,target),y=0;
        feedforward::apply(r,p,y,t,0,0,0,FlightMode::DEPTH_HOLD,true);
        close(r,initial_r); close(p,initial_p); close(t,initial_t);
    }
    puts("trim: Ki=0/0.1/1/2, both signs, clamp, current+next cycle conserved");
}
