// A hull turned through a fixed earth field: the heading reference taken at any heading and
// tilt must be the same one (audit H-18). The field, the hull's attitude and the chip's
// mounting are built here from rotations; nothing is copied from yaw_ref.cpp.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "config.h"
#include "comms/params.h"
#include "control/rotation.h"
#include "control/yaw_ref.h"
#include "drivers/bno085.h"
#include "state_types.h"

Params g_params{};
SystemState g_state;
namespace bno085 {
#include "attitude_decode.inc"
}
using rotation::Quaternion;
using rotation::Vector;

constexpr float rad = .01745329252f;
constexpr float gameZero = 77;          // where the gyro-only yaw happened to start, deg
static const Vector ironOffset{12, -7, 4}, ironScale{1.1f, .9f, 1.05f};

// The chip lies turned over with its X to starboard: X = starboard, Y = forward, Z = up.
static Vector toChip(Vector body) { return {body.y, body.x, -body.z}; }

static float errorDeg(float roll, float pitch, float heading, yaw_ref::State expected) {
    const Vector earth{18, 0, 31};      // north, east, down: 60 degrees of dip, uT
    const auto hull = Quaternion::fromEuler(roll*rad, pitch*rad, heading*rad);
    const Vector field = toChip(hull.inverse().rotate(earth));
    const Vector raw{field.x/ironScale.x+ironOffset.x, field.y/ironScale.y+ironOffset.y,
                     field.z/ironScale.z+ironOffset.z};
    // What the chip's own gyro fusion says: the same attitude from another yaw origin.
    const auto game = Quaternion::fromEuler(roll*rad, pitch*rad, (heading-gameZero)*rad);
    const Vector axis = toChip(game.v);
    bno085::Sample sample;
    assert(bno085::decodeAttitude(game.w, axis.x, axis.y, axis.z, sample));

    yaw_ref::reset();
    for (int i = 0; i < 150; ++i, host_millis += 10)
        yaw_ref::update(raw.x, raw.y, raw.z, 0, sample.roll, sample.pitch, sample.yaw, true);
    assert(yaw_ref::state() == expected);
    return remainderf(yaw_ref::offset()/rad - gameZero, 360);
}

int main() {
    g_state.initMutexes();
    g_params.mag_yaw_ref = 1;
    g_params.mag_field_min = 5;
    g_params.mag_field_max = 100;
    g_state.cal.mag_offset = {ironOffset.x, ironOffset.y, ironOffset.z};
    g_state.cal.mag_scale = {ironScale.x, ironScale.y, ironScale.z};
    host_millis = 1000;
    float worst = 0;
    for (float roll : {0.f, 15.f, -20.f})
        for (float pitch : {0.f, 12.f, -18.f})
            for (float heading = -180; heading < 180; heading += 30)
                worst = fmaxf(worst, fabsf(errorDeg(roll, pitch, heading, yaw_ref::State::LOCKED)));
    printf("yaw_ref: worst heading reference error %.3f deg over 108 poses\n", worst);
    assert(worst < .1f);
}
