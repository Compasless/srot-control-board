#include <cassert>
#include <cmath>
#include <cstdio>
#include "comms/params.h"
#include "control/attitude_control.h"
#include "control/movement.h"
#include "control/pattern.h"
#include "control/stunt.h"

Params g_params{};
using rotation::Quaternion;
using rotation::Vector;

static constexpr float quarterTurn = 1.57079632679f;
static constexpr float dt = .005f;
static Vector torque;

static void sample(Quaternion orientation, bool advance = true) {
    if (advance) host_millis += 5;
    attitude::setMeasurement(orientation, micros());
}

static bool stuntUpdate(Vector gyro) {
    return stunt::update(0, 0, gyro.x, gyro.y, gyro.z, dt, torque.x, torque.y, torque.z);
}

int main() {
    g_params.ang_rll_p = g_params.ang_pit_p = g_params.ang_yaw_p = 4;
    g_params.rat_rll_p = g_params.rat_pit_p = g_params.rat_yaw_p = .25f;
    g_params.stunt_rate = 90;
    host_millis = 100;

    // A signed full turn should follow the captured axis through inversion.
    for (float direction : {-1.f,1.f}) {
        const Vector axis{0,1,0};
        const Quaternion entry = Quaternion::fromEuler(.2f,.3f,-.4f);
        const float speed = direction*quarterTurn;
        stunt::start(StuntAxis::PITCH,360,direction*90);
        sample(entry);
        assert(stuntUpdate(axis*speed));
        for (int i=0;i<100;++i) {
            sample(entry, false);
            assert(stuntUpdate(axis*speed));
        }
        assert(stunt::progress() == 0);

        for (unsigned i=1;i<=800;++i) {
            const auto attitude = entry*Quaternion::fromVector(axis*(i*dt*speed));
            sample(attitude);
            assert(stuntUpdate(axis*speed));
            assert(std::fabs(torque.x)+std::fabs(torque.z) < 1e-4f);
            const float demandedRate = torque.y/.25f+speed;
            if (i == 400) assert(demandedRate*direction > 1.5f);
            if (i == 790) assert(demandedRate*direction < 1.f);
        }
        assert(stunt::progress() >= .997f);
        const auto upright = entry*Quaternion::fromVector(axis*(800*dt*speed));
        sample(upright);
        assert(stuntUpdate({}));
        for (int i=0;i<50;++i) {
            sample(upright,false);
            assert(stuntUpdate({}));
        }
        unsigned settleSamples = 0;
        do {
            sample(upright);
            assert(++settleSamples < 100);
        } while (stuntUpdate({}));
        assert(settleSamples >= 30 && stunt::outcome() == MoveOutcome::REACHED);
        assert(torque.norm() == 0);
    }

    // Wrong-way or off-axis rates do not complete the requested rotation.
    const auto tilted = Quaternion::fromEuler(.4f,.7f,0);
    const Vector noYaw = tilted.inverse().rotate({0,1,0});
    stunt::start(StuntAxis::YAW,90,90);
    for (int i=0;i<250;++i) {
        sample(tilted);
        assert(stuntUpdate(noYaw*quarterTurn));
    }
    assert(stunt::progress() < 1e-4f);
    for (int i=0;i<200;++i) {
        sample(tilted);
        assert(stuntUpdate(tilted.inverse().rotate({0,0,-quarterTurn})));
    }
    assert(stunt::progress() == 0);
    host_millis += 21;
    sample(tilted,false);
    assert(!stuntUpdate({}) && stunt::outcome() == MoveOutcome::FAILED);
    assert(torque.norm() == 0);

    // PATTERN uses local down even while the body is tilted.
    pattern::start(.5f,1,0);
    float heave;
    auto patternTick = [&](Quaternion attitude, Vector gyro, float depth) {
        sample(attitude);
        const Vector euler = attitude.euler();
        return pattern::update(euler.x,euler.y,euler.z,gyro.x,gyro.y,gyro.z,depth,
                               dt,host_millis,true,torque.x,torque.y,torque.z,heave);
    };
    for (unsigned i=0;i<=800;++i) {
        auto attitude = Quaternion::fromEuler(0,0,i*dt*quarterTurn)*tilted;
        assert(patternTick(attitude,attitude.inverse().rotate({0,0,quarterTurn}),1));
        assert(pattern::step() == PatternStep::TURN_360);
    }
    for (int i=0;i<50;++i) assert(patternTick(tilted,{},1));
    assert(pattern::step() == PatternStep::TURN_360);
    unsigned levelSamples = 0;
    while (pattern::step() == PatternStep::TURN_360) {
        assert(++levelSamples < 250);
        assert(patternTick({},{},1));
    }
    assert(pattern::step() == PatternStep::HEADROOM);
    assert(patternTick(tilted,{},1));
    assert(torque.x < 0 && torque.y < 0);

    movement::enter(1);
    movement::start(movement::Type::STYLE,1,0,0,0,10,0,1);
    bool running = false;
    auto styleTick = [&](float angle, float rate) {
        sample(Quaternion::fromEuler(angle,0,0));
        return movement::update(0,0,0,rate,0,0,1,nullptr,dt,running,true,true,host_millis);
    };
    for (unsigned i=0;i<=800;++i) assert(styleTick(i*dt*quarterTurn,quarterTurn).spin);
    unsigned styleSettling = 0;
    while (styleTick(0,0).spin) assert(++styleSettling < 100);
    assert(styleSettling >= 30 && movement::outcome() == MoveOutcome::REACHED);
    styleTick(0,0);
    assert(!running && movement::type() == movement::Type::NONE);

    // The AUTO TURN settling gate measures about local down. Body-Z alone
    // reads low enough to settle early while the vehicle is banked.
    movement::enter(1);
    movement::start(movement::Type::TURN,0,90,1,0,5,0,1);
    const auto banked = Quaternion::fromEuler(.65f,0,0);
    auto turnTick = [&](float rate) {
        sample(banked);
        const Vector gyro = banked.inverse().rotate({0,0,rate});
        return movement::update(.65f,0,0,gyro.x,gyro.y,gyro.z,1,nullptr,dt,
                                running,true,true,host_millis);
    };
    for (int i=0;i<100;++i) {
        assert(turnTick(.10f).yaw_lock_valid && running);
        assert(movement::outcome() != MoveOutcome::REACHED);
    }
    for (int i=0;i<100 && running;++i) turnTick(0);
    assert(!running && movement::outcome() == MoveOutcome::REACHED);

    // A lagging plant can still overshoot with a limited rate command.
    // Exercise the arrival condition with torque driving the simulated rate.
    g_params.rat_rll_p = .7f;
    g_params.rat_rll_i = .8f;
    g_params.rat_rll_imax = .5f;
    g_params.rat_rll_ff = .25f;
    for (float timeConstant : {.16f,.25f,.40f}) {
        stunt::start(StuntAxis::ROLL,360,90);
        float angle = 0, rate = 0;
        bool spinning = true;
        for (int i=0; i<2200 && spinning; ++i) {
            sample(Quaternion::fromEuler(angle,0,0));
            spinning = stuntUpdate({rate,0,0});
            if (spinning) {
                rate += (3.5f*torque.x-rate)*dt/timeConstant;
                angle += rate*dt;
            }
        }
        assert(!spinning && stunt::outcome() == MoveOutcome::REACHED);
        assert(std::fabs(angle-4*quarterTurn) <= quarterTurn/90);
        assert(std::fabs(rate) <= .10f);
    }
    puts("ICM turns: shared rate shaping, signed sample travel, axis alignment and settled handoff PASS");
}
