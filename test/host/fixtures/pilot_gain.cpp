// The live pilot gain against a companion that writes JS_GAIN_DEFAULT after the board has
// booted, which is every companion: telemetry reads the gain from the first second.
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"

SystemState g_state;
Params g_params;
namespace mav_stream { void sendStatusText(uint8_t, const char*) {} }

#include "pilot_gain.inc"

static void write(float value) {             // the tail of an accepted PARAM_SET
    const char* name = "JS_GAIN_DEFAULT";
    g_params.js_gain_default = value;
#include "pilot_gain_write.inc"
}

static unsigned failed = 0;
static void check(bool ok, const char* what) {
    printf("pilot_gain: %s %s\n", what, ok ? "PASS" : "FAIL");
    if (!ok) ++failed;
}
static bool is(float g) { return fabsf(pilotGain() - g) < 1e-6f; }

int main() {
    g_state.mtx_control = xSemaphoreCreateMutex();
    g_params.js_gain_default = 0.5f;
    check(is(0.5f), "boots_at_the_parameter");

    write(1.0f);
    check(is(1.0f), "a_write_after_boot_reaches_the_sticks");

    adjustGain(-GAIN_STEP);
    check(is(0.9f), "a_button_steps_it");
    check(fabsf(g_params.js_gain_default - 1.0f) < 1e-6f, "a_button_leaves_the_parameter");

    // A companion restarts and writes its gain while someone is driving.
    g_state.control.armed = true;
    write(0.3f);
    check(is(0.9f), "an_armed_write_moves_no_stick");
    g_state.control.armed = false;
    check(is(0.3f), "it_takes_effect_on_disarm");

    g_state.control.armed = true;
    write(1.0f);
    adjustGain(+GAIN_STEP);                  // the pilot steps after the write
    g_state.control.armed = false;
    check(is(0.4f), "the_pilots_later_step_wins");

    write(5.0f);
    check(is(GAIN_MAX), "a_write_is_clamped");
    return failed ? 1 : 0;
}
