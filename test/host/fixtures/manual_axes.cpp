// MANUAL_CONTROL to the six setpoints: the four stick axes as before, and the
// pitch and roll extension axes only when the sender says they are valid.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "common/mavlink.h"
#include "comms/manual_axes.h"

static bool near(float a, float b) { return fabsf(a - b) < 1e-6f; }

// Through the wire, so the truncation of trailing zero bytes is part of the test.
static manual_axes::Setpoints viaWire(int16_t x, int16_t y, int16_t z, int16_t r,
                                      uint8_t ext, int16_t s, int16_t t, float gain) {
    mavlink_message_t msg;
    mavlink_msg_manual_control_pack(255, 191, &msg, 1, x, y, z, r, 0, 0, ext, s, t,
                                    0, 0, 0, 0, 0, 0);
    mavlink_manual_control_t mc;
    mavlink_msg_manual_control_decode(&msg, &mc);
    return manual_axes::fromManualControl(mc.x, mc.y, mc.z, mc.r, mc.enabled_extensions,
                                          mc.s, mc.t, gain);
}

int main() {
    // The stick is unchanged: gain applies, 500 is neutral heave.
    manual_axes::Setpoints sp = viaWire(1000, -500, 750, 250, 0, 0, 0, 0.5f);
    assert(near(sp.forward, 0.5f) && near(sp.lateral, -0.25f));
    assert(near(sp.throttle, 0.25f) && near(sp.yaw, 0.125f));
    assert(sp.pitch == 0.0f && sp.roll == 0.0f);

    // An old sender: no extension bits. Whatever sits in s and t is not an attitude.
    sp = viaWire(0, 0, 500, 0, 0, 900, -900, 1.0f);
    assert(sp.pitch == 0.0f && sp.roll == 0.0f);

    // Each bit enables its own axis and not the other.
    sp = viaWire(0, 0, 500, 0, manual_axes::EXT_PITCH, 400, -900, 1.0f);
    assert(near(sp.pitch, 0.4f) && sp.roll == 0.0f);
    sp = viaWire(0, 0, 500, 0, manual_axes::EXT_ROLL, 400, -900, 1.0f);
    assert(sp.pitch == 0.0f && near(sp.roll, -0.9f));
    sp = viaWire(0, 0, 500, 0, manual_axes::EXT_PITCH | manual_axes::EXT_ROLL, -250, 600, 1.0f);
    assert(near(sp.pitch, -0.25f) && near(sp.roll, 0.6f));

    // The pilot gain scales the stick and never the commanded attitude.
    sp = viaWire(1000, 0, 500, 0, manual_axes::EXT_PITCH | manual_axes::EXT_ROLL, 500, 500, 0.2f);
    assert(near(sp.forward, 0.2f) && near(sp.pitch, 0.5f) && near(sp.roll, 0.5f));

    // Out-of-range wire values are clamped, on every axis.
    sp = viaWire(32767, -32768, 32767, -32768, 3, 32767, -32768, 1.0f);
    assert(near(sp.forward, 1.0f) && near(sp.lateral, -1.0f) && near(sp.throttle, 1.0f));
    assert(near(sp.yaw, -1.0f) && near(sp.pitch, 1.0f) && near(sp.roll, -1.0f));

    // Extension bits this board does not read (aux axes) enable nothing.
    sp = viaWire(0, 0, 500, 0, 0xFC, 700, 700, 1.0f);
    assert(sp.pitch == 0.0f && sp.roll == 0.0f);

    puts("manual_axes: stick unchanged; pitch and roll only when their bits are set");
    return 0;
}
