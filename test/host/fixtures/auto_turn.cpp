// An AUTO turn on the plant measured in water on 2026-12-15, with the gains it flew.
//
// Two relative 90s came out at +183.6 and +183.8 degrees: each 90 overshot ~3.7.
// The plant fitted from the PID trace: yaw angular acceleration about 60 rad/s^2
// per unit output, about 100 ms from command to motion. The turn commanded
// err * ATC_ANG_YAW_P, which asks to brake faster than ATC_ACC_Y_MAX lets the
// shaped rate follow, so the hull carried past. Bar: overshoot under 1 degree,
// settled within the move's own timeout.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "comms/params.h"
#include "control/attitude_control.h"
#include "control/movement.h"

Params g_params{};
using rotation::Quaternion;

static constexpr float kDt = .002f;               // the control loop, 500 Hz
// Measured: about 60 rad/s^2 per unit yaw output and 100 ms. Each turn is flown on
// plants either side of that, because a law tuned to one guess of the plant is a fit.
static float kAuthority = 60.f;
static unsigned kDelayTicks = 50;
static constexpr unsigned kMaxDelay = 100;
// Yaw damping, 1/s. A steady turn on 2026-12-15 took 0.109 of yaw output per rad/s,
// so the hull's damping is that times the authority; flown at +-30 % of the fit.
static float kDrag = 6.5f;

static void flownGains() {
    g_params.ang_rll_p = g_params.ang_pit_p = 4; g_params.ang_yaw_p = 6;
    g_params.rat_rll_p = .035f; g_params.rat_rll_i = .015f; g_params.rat_rll_d = .0006f;
    g_params.rat_pit_p = .045f; g_params.rat_pit_i = .018f; g_params.rat_pit_d = .0015f;
    g_params.rat_yaw_p = .18f;  g_params.rat_yaw_i = .05f;  g_params.rat_yaw_d = .001f;
    g_params.rat_rll_imax = g_params.rat_pit_imax = .444f; g_params.rat_yaw_imax = .222f;
    g_params.rat_rll_fltd = g_params.rat_pit_fltd = g_params.rat_yaw_fltd = 30;
    g_params.rat_rll_smax = g_params.rat_pit_smax = g_params.rat_yaw_smax = DEF_ICM_RATE_SMAX;
    g_params.rat_rll_pdmx = g_params.rat_pit_pdmx = 1; g_params.rat_yaw_pdmx = .3f;
    g_params.atc_acc_roll = g_params.atc_acc_pitch = 70; g_params.atc_acc_yaw = 90;
    g_params.move_yaw_rate = 45; g_params.pilot_yaw_rate = 160;
    g_params.move_depth_rate = .1f; g_params.move_cruise_max = .8f;
}

// Fly one relative turn; return the overshoot past the target in degrees.
static float fly(float degrees, unsigned& ticks) {
    float psi = 0, r = 0, delayed[kMaxDelay]{};
    unsigned head = 0;
    attitude::reset();
    movement::enter(.2f);
    attitude::setMeasurement(Quaternion::fromEuler(0, 0, psi), micros());
    movement::start(movement::Type::TURN, degrees, 0, 0, 0, 20, psi, .2f);
    const float target = degrees * .01745329252f;
    float furthest = 0;
    bool running = true;
    for (ticks = 0; running && ticks < 10000; ++ticks) {
        host_millis += 2;
        attitude::setMeasurement(Quaternion::fromEuler(0, 0, psi), micros());
        const auto md = movement::update(0, 0, psi, 0, 0, r, .2f, nullptr, kDt, running,
                                         true, true, millis());
        if (md.yaw_lock_valid) attitude::holdYaw(md.yaw_lock);
        float roll, pitch, yaw;
        attitude::stabilize(0, 0, 0, 0, 0, psi, 0, 0, r, kDt, roll, pitch, yaw,
                            md.yaw_rate_rad_s);
        const float applied = delayed[head];
        delayed[head] = yaw;
        head = (head + 1) % kDelayTicks;
        r += (kAuthority * applied - kDrag * r) * kDt;
        psi += r * kDt;
        furthest = fmaxf(furthest, degrees > 0 ? psi : -psi);
    }
    assert(!running);
    assert(movement::outcome() == MoveOutcome::REACHED);
    return (furthest - fabsf(target)) * 57.2957795f;
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    flownGains();
    g_params.rat_yaw_ff = DEF_RAT_YAW_FF;
    g_params.turn_hold_i = DEF_TURN_HOLD_I;
    host_millis = 1000;
    // Plants around the measurement: authority and delay as fitted, damping tied to
    // the measured steady-turn output. Stiffer and slower together (90 rad/s^2 at
    // 100 ms, or any at 150 ms) the yaw RATE loop itself oscillates at ATC_RAT_YAW_P
    // 0.18 under any turn law.
    struct Plant { float authority; unsigned delay; };
    for (float k : {0.076f, 0.109f, 0.142f})
    for (Plant plant : {Plant{40, 30}, Plant{40, 50}, Plant{60, 30}, Plant{60, 50}, Plant{90, 30}})
    for (float degrees : {90.f, -90.f, 30.f, 180.f}) {
        kAuthority = plant.authority;
        kDelayTicks = plant.delay;
        kDrag = k * plant.authority;
        unsigned ticks = 0;
        const float over = fly(degrees, ticks);
        printf("hull %.3f authority %2.0f delay %3u ms turn %+4.0f: overshoot %.2f deg, done in %.2f s\n",
               k, plant.authority, plant.delay * 2, degrees, over, ticks * kDt);
        // TURN_HOLD_I holds the yaw rate integrator through the cruise: over these 60 turns
        // the worst overshoot fell from 1.01 to 0.74 degrees and the mean from 0.39 to
        // 0.17, for 90s about 0.1 s slower (worst 3.46 to 3.60 s). Water asked for
        // accuracy (each 90 within 2 degrees, measured-bars 124), so the bars are 0.8
        // degrees, which the law without the hold fails, and 3.7 s.
        assert(over < 0.8f);
        if (fabsf(degrees) == 90.f) assert(ticks * kDt < 3.7f);
    }
    printf("auto_turn: PASS\n");
    return 0;
}
