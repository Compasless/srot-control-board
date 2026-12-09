#include <cassert>
#include <cmath>
#include <cstdint>
#include "config.h"
#include "thruster_link_proto.h"

#include "pico_stall_constants.inc"

static bool armed = true;
static uint8_t present = 1;
static int16_t rv[TL_NUM_THRUSTERS] = {1200};
static float s_filt_rpm[TL_NUM_THRUSTERS] = {};
static uint32_t s_nospin_ms[TL_NUM_THRUSTERS] = {};
static uint8_t status[TL_NUM_THRUSTERS] = {};
static uint8_t fault = 0;

static void update(uint32_t now) {
    fault = 0;
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
#include "pico_stall_logic.inc"
    }
}

int main() {
    update(10);
    update(310);
    assert(fault == 0);
    update(1011);
    assert((fault & 1) && (status[0] & TL_ST_ALERT));

    s_filt_rpm[0] = 250.0f;
    update(1020);
    assert(s_nospin_ms[0] == 0);
    assert(fault == 0);
    s_filt_rpm[0] = 0.0f;
    update(1030);
    update(2030);
    assert(fault == 0);
    update(2031);
    assert(fault & 1);

    rv[0] = 1048;
    update(2040);
    assert(s_nospin_ms[0] == 0 && fault == 0);
}
