#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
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
static bool feedback_fresh = true;
static uint32_t now_us = 0;
static uint32_t micros() { return now_us; }
static bool rpmFeedbackFresh(int, uint32_t) { return feedback_fresh; }


static void update(uint32_t now) {
    fault = 0;
    now_us = now * 1000u;
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        status[i] = 0;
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

    struct Boundary { int16_t raw; bool eligible; };
    const Boundary cases[] = {
        {-1,false}, {0,false}, {1,false}, {47,false}, {48,false}, {49,false},
        {107,false}, {108,true}, {987,true}, {988,true}, {1047,true}, {1048,false},
        {1049,false}, {1108,false}, {1109,true}, {2047,true}, {2048,false}
    };
    for (auto boundary : cases) {
        rv[0] = boundary.raw;
        s_nospin_ms[0] = 0;
        update(100);
        update(100 + RPM_FAULT_MS);
        assert(fault == 0);
        update(101 + RPM_FAULT_MS);
        assert(bool(fault & 1) == boundary.eligible);
        assert(bool(status[0] & TL_ST_ALERT) == boundary.eligible);
    }
    // Both maximum directions require a continuously fresh near-zero sample.
    for (int16_t raw : {int16_t(1047), int16_t(2047)}) {
        rv[0] = raw; s_nospin_ms[0] = 0;
        update(100);
        feedback_fresh = false;
        update(101 + RPM_FAULT_MS);
        assert(fault == 0 && s_nospin_ms[0] == 0);
        feedback_fresh = true;
        update(2000);
        assert(fault == 0);
        update(2001 + RPM_FAULT_MS);
        assert(fault & 1);
        armed = false;
        update(4000);
        assert(fault == 0 && s_nospin_ms[0] == 0);
        armed = true; present = 0;
        update(5000); update(5001 + RPM_FAULT_MS);
        assert(fault == 0 && s_nospin_ms[0] == 0);
        present = 1;
        s_filt_rpm[0] = NAN;
        update(7000); update(7001 + RPM_FAULT_MS);
        assert(fault == 0 && s_nospin_ms[0] == 0);
        s_filt_rpm[0] = -250.0f;
        update(9000); update(9001 + RPM_FAULT_MS);
        assert(fault == 0 && s_nospin_ms[0] == 0);
        s_filt_rpm[0] = 0;
    }
    puts("pico_stall: both DShot bands, boundaries, full reverse/forward, original hold time, RPM expiry/recovery, disarm, absence and invalid speed");
}
