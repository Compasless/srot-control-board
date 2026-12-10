#include <cassert>
#include <cstdio>
#include "control/pid.h"
#include "control/attitude_control.h"
#include "comms/params.h"
Params g_params{};
static PID controller() {
    PID pid;
    pid.setGains(0,1,0);
    pid.setLimits(1,1);
    pid.setFilters(0,0);
    return pid;
}

static void verifyModelFeedforward() {
    for (float sign : {-1.f, 1.f}) {
        g_params = Params{};
        g_params.atc_drag_rll = g_params.atc_drag_pit = g_params.atc_drag_yaw = .25f;
        g_params.xc_yaw2rll = .2f;
        g_params.xc_yaw2pit = -.3f;
        attitude::reset();
        float roll, pitch, yaw;
        attitude::acro(0,0,0,sign,sign,sign,.002f,roll,pitch,yaw);
        assert(roll == 0 && pitch == 0 && yaw == 0);
        attitude::acro(sign*.25f,sign*.25f,sign*.25f,0,0,0,.002f,roll,pitch,yaw);
        assert(fabsf(roll-sign*.45f) < 1e-5f && fabsf(pitch+sign*.05f) < 1e-5f);
        assert(fabsf(yaw-sign*.25f) < 1e-5f);

        // Drive the PID to the rail with drag alone and check that the hidden
        // integral cannot build against that torque.
        g_params.atc_drag_yaw = 1.5f;
        g_params.rat_yaw_i = g_params.rat_yaw_imax = 1.f;
        for (unsigned tick = 0; tick < 250; ++tick) {
            attitude::acro(0,0,sign*.25f,0,0,0,.002f,roll,pitch,yaw);
            assert(yaw == sign && attitude::rateIntegralOutput(2) == 0);
        }
        assert(attitude::rateAxis(2,sign,0,.002f) == sign*.002f);
    }
}

int main() {
    verifyModelFeedforward();
    for (float sign : {-1.0f,1.0f}) {
        auto saturated=controller();
        auto partial=controller();
        for (int i=0;i<4000;++i) {
            assert(saturated.update(sign*.5f,0,.002f,sign*1.2f)==sign);
            partial.update(sign*.5f,0,.002f,sign*.5f);
        }
        assert(saturated.integral()==0);
        assert(fabsf(partial.integral())>.49f && fabsf(partial.integral())<.502f);
        const float before=partial.integral();
        partial.update(-sign*.2f,0,.002f,sign*1.2f);
        assert(fabsf(partial.integral())<fabsf(before));
        auto starved=controller();
        starved.setAuthority(.5f);
        for (int i=0;i<100;++i) starved.update(sign*.2f,0,.002f,sign*.5f);
        assert(starved.integral()==0);
        starved.update(-sign*.2f,0,.002f,sign*.5f);
        assert(starved.integral()*sign<0);
    }
    auto implicit=controller(), explicit_zero=controller();
    for (int i=0;i<1000;++i) {
        const float target=sinf(i*.03f), measured=cosf(i*.02f)*.2f;
        assert(implicit.update(target,measured,.002f)==explicit_zero.update(target,measured,.002f,0));
    }
    // Rejected inputs leave the next derivative/filter/integral result untouched.
    for (float bad : {NAN,INFINITY,-INFINITY}) {
        auto trial=controller(), baseline=controller();
        trial.setGains(.2f,.1f,.01f); baseline.setGains(.2f,.1f,.01f);
        trial.setFilters(5,5); baseline.setFilters(5,5);
        trial.update(.3f,.1f,.002f,.1f); baseline.update(.3f,.1f,.002f,.1f);
        assert(trial.update(.9f,.8f,.002f,bad)==0);
        assert(trial.update(.9f,.8f,bad,.1f)==0);
        assert(trial.update(.4f,.2f,.002f,.1f)==baseline.update(.4f,.2f,.002f,.1f));
    }
    // Both normal attitude entry points include FF for all three axes.
    for (float sign : {-1.0f,1.0f}) for (bool acro : {false,true}) {
        g_params=Params{};
        g_params.rat_rll_i=g_params.rat_pit_i=g_params.rat_yaw_i=1;
        g_params.rat_rll_imax=g_params.rat_pit_imax=g_params.rat_yaw_imax=1;
        g_params.rat_rll_ff=g_params.rat_pit_ff=g_params.rat_yaw_ff=10;
        g_params.ang_rll_p=g_params.ang_pit_p=6;
        g_params.pilot_yaw_rate=90;
        attitude::reset();
        for (int i=0;i<1000;++i) {
            float roll,pitch,yaw;
            if (acro) attitude::acro(sign,sign,sign,0,0,0,.002f,roll,pitch,yaw);
            else attitude::stabilize(sign,sign,sign,0,0,0,0,0,0,.002f,roll,pitch,yaw);
            assert(roll==sign && pitch==sign && yaw==sign);
            for (int axis=0;axis<3;++axis) assert(attitude::rateIntegral(axis)==0);
        }
    }
    puts("rate_feedforward: both rails, combined saturation, unwind, allocation loss, zero-FF compatibility, invalid inputs and all STABILIZE/ACRO axes");
}
