#pragma once
// =============================================================================
//  comms/manual_axes — MANUAL_CONTROL's axes as the six setpoints the loop flies.
//
//  x, y, z and r are the stick the board has always read. s and t are MAVLink's
//  extension axes: s is "pitch-only", valid when enabled_extensions bit 0 is
//  set; t is "roll-only", valid with bit 1. Before this file the board decoded
//  neither, so sp_pitch and sp_roll were zero from every sender and a companion
//  had no way to ask a six-axis hull for two of its axes.
//
//  A sender that does not set a bit commands level on that axis, whatever s or
//  t holds: the frame is truncated on the wire when the extensions are zero, and
//  an old sender's bytes there must never become an attitude.
//
//  Pure: no state, no Arduino and no MAVLink dialect (a caller has its own), so
//  the host harness runs the same lines.
// =============================================================================
#include <stdint.h>

namespace manual_axes {

static const uint8_t EXT_PITCH = 0x01;   // s is valid
static const uint8_t EXT_ROLL  = 0x02;   // t is valid

struct Setpoints {
    float forward, lateral, throttle, yaw;   // -1..1, a pilot's scaled by the gain
    float pitch, roll;                       // -1..1 of the mode's own limit, NOT scaled
};

// The companion on the wire: srot_protocol.SOURCE_SYSID / SOURCE_COMPID on the
// host. Named here and not read from FS_GCS_SYSID / FS_GCS_COMPID, where a zero
// means "anyone": a wildcard there must not hand a human pilot full stick.
static const uint8_t COMPANION_SYSID  = 255;
static const uint8_t COMPANION_COMPID = 191;    // MAV_COMP_ID_ONBOARD_COMPUTER

// The pilot gain belongs to the hand on the stick. A companion sends the thrust
// it computed, and a gain button pressed on deck must not halve it.
static inline float gainFor(uint8_t sysid, uint8_t compid, float pilot_gain) {
    return (sysid == COMPANION_SYSID && compid == COMPANION_COMPID) ? 1.0f : pilot_gain;
}

static inline float clampAxis(float v, float lo, float hi) {
    // A raw int16 on the wire: MAVLink does not enforce the range, so clamp here,
    // at the one place the value enters the vehicle.
    return v < lo ? lo : (v > hi ? hi : v);
}

// `gain` is gainFor(sender). It scales the four stick axes. Pitch
// and roll are NOT scaled by it: in STABILIZE and DEPTH_HOLD they are
// an ANGLE (the fraction of MAX_LEAN_RAD), and a gain button pressed on a
// joystick must not change the angle a mission asked the hull to hold.
static inline Setpoints fromManualControl(int16_t x, int16_t y, int16_t z, int16_t r,
                                          uint8_t enabled_extensions, int16_t s, int16_t t,
                                          float gain) {
    Setpoints sp;
    sp.forward  = clampAxis((float)x, -1000.0f, 1000.0f) / 1000.0f * gain;
    sp.lateral  = clampAxis((float)y, -1000.0f, 1000.0f) / 1000.0f * gain;
    sp.throttle = (clampAxis((float)z, 0.0f, 1000.0f) - 500.0f) / 500.0f * gain;   // 500 = neutral
    sp.yaw      = clampAxis((float)r, -1000.0f, 1000.0f) / 1000.0f * gain;
    sp.pitch = (enabled_extensions & EXT_PITCH)
             ? clampAxis((float)s, -1000.0f, 1000.0f) / 1000.0f : 0.0f;
    sp.roll  = (enabled_extensions & EXT_ROLL)
             ? clampAxis((float)t, -1000.0f, 1000.0f) / 1000.0f : 0.0f;
    return sp;
}

}  // namespace manual_axes
