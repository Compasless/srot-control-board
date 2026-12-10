#include <cassert>
#include <cmath>
#include <cstdio>
#include "comms/params.h"
#include "control/depth_control.h"

Params g_params{};

static float velocityError(bool inertial, float frequency, float pressureNoise) {
    constexpr float dt = .002f;
    const float omega = 6.2831853f*frequency;
    constexpr float velocityAmplitude = .15f;
    constexpr uint32_t pressurePeriods[]{42, 50, 58, 50};
    const uint32_t start = 1000;
    uint32_t pressureStamp = 0, accelStamp = 0, nextPressure = start, nextAccel = start;
    unsigned pressureIndex = 0, accelIndex = 0;
    float target, pressure = 2, accel = 0;
    double errorSq = 0;
    depth::reset(2);
    for (unsigned i = 0; i < 7000; ++i) {
        host_millis = start+i*2;
        const float t = i*dt;
        if (host_millis >= nextPressure) {
            pressureStamp = millis();
            nextPressure += pressurePeriods[pressureIndex++%4];
            pressure = 2 + velocityAmplitude/omega*sinf(omega*t)
                         + pressureNoise*sinf(38.32743f*t);
        }
        if (host_millis >= nextAccel) {
            accelStamp = micros();
            nextAccel += accelIndex++%2 ? 4 : 6;
            accel = -omega*velocityAmplitude*sinf(omega*t) + .05f + .22f*sinf(253.8938f*t);
        }
        depth::setPressureSampleStamp(pressureStamp);
        depth::setVerticalAcceleration(inertial ? accelStamp : 0, accel);
        const float estimated = depth::update(0,pressure,dt,target);
        const float error = estimated-velocityAmplitude*cosf(omega*t);
        if (i >= 1000) errorSq += error*error;
    }
    return std::sqrt(errorSq/6000);
}

int main() {
    // Unit derivative gain exposes the measured rate directly as heave.
    g_params.depth_d = 1.f;
    for (float frequency : {.4f, .8f, 1.2f}) {
        for (float noise : {0.f, .016f}) {
            const float pressure = velocityError(false,frequency,noise);
            const float fused = velocityError(true,frequency,noise);
            std::printf("depth rate RMS at %.1f Hz, %.3f m pressure tone: %.4f -> %.4f m/s\n",
                        frequency,noise,pressure,fused);
            assert(fused < (noise > 0 ? .94f : .65f)*pressure);
        }
    }

    depth::reset(1);
    float target, output = 0;
    host_millis = 200000;
    for (unsigned i = 0; i < 350; ++i) {
        host_millis += 5;
        if (i%10 == 0) depth::setPressureSampleStamp(millis());
        depth::setVerticalAcceleration(micros(),1);
        output = depth::update(0,1,.005f,target);
        if (i<10) assert(output==0); // pressure rate needs two samples
    }
    assert(output > .015f && output < .171f);
    const float lastAided = output;
    const uint32_t lastInertial = micros();
    // A held inertial sample is not integrated twice and ages out by itself.
    for (unsigned i = 1; i <= 40; ++i) {
        host_millis += 5;
        if (i%10 == 0) depth::setPressureSampleStamp(millis());
        depth::setVerticalAcceleration(lastInertial, 4);
        output = depth::update(0,1,.005f,target);
        if (i<4) assert(output==lastAided);
        else assert(output<lastAided);
    }
    assert(output < .001f);
    for (unsigned i = 0; i < 50; ++i) {
        host_millis += 5;
        depth::setVerticalAcceleration(micros(), 3);
        output = depth::update(0,1,.005f,target);
    }
    assert(output == 0); // fresh ICM alone cannot sustain pressure damping
    puts("depth_rate_aid: phase tracking, rejected startup without pressure rate, stale inertial and pressure dropout");
}
