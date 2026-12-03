#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include "comms/mavlink_bridge.h"
#include "comms/flare_order.cpp"

namespace mav_stream {
void sendStatusText(uint8_t, const char*) {}
}

// Execute the complete production command case. The source clock and command
// owner are deterministic boundaries; no radio, hardware or task is simulated.
static uint32_t s_received_ms = 0;
static uint8_t dispatch(uint16_t command, const float p[7]) {
    switch (command) {
#include "flare_command.inc"
        default: return MAV_RESULT_UNSUPPORTED;
    }
}

static unsigned failed = 0;
static void check(bool condition, const char* name) {
    printf("flare_order: %s %s\n", name, condition ? "PASS" : "FAIL");
    if (!condition) ++failed;
}

int main() {
    uint32_t digits = 0, stamp = 0;
    uint16_t nonce = 0;
    check(!flare_order::get(digits, nonce, stamp), "no_order_before_first_command");

    const float first[7] = {1, 2, 3, 0, 0, 0, 42};
    s_received_ms = 800;
    host_millis = 1000;
    check(dispatch(MAV_CMD_SROT_FLARE_ORDER, first) == MAV_RESULT_ACCEPTED,
          "first_command_ack");
    check(flare_order::get(digits, nonce, stamp) && digits == 123 && nonce == 42 && stamp == 800,
          "first_receive_time_survives_queue_delay");

    // A lost ACK can make the sender repeat into a later mission. That retry
    // must not make an order latched before mission start look newly supplied.
    const uint32_t next_mission_start = 2000;
    s_received_ms = 3000;
    host_millis = 3200;
    check(dispatch(MAV_CMD_SROT_FLARE_ORDER, first) == MAV_RESULT_ACCEPTED,
          "identical_retry_ack");
    flare_order::get(digits, nonce, stamp);
    check(stamp == 800 && stamp < next_mission_start,
          "identical_retry_keeps_first_time_and_remains_pre_mission");

    // The same colour order is legitimate for another run when the sender
    // explicitly creates a new command identity.
    const float next[7] = {1, 2, 3, 0, 0, 0, 43};
    s_received_ms = 3400;
    host_millis = 3500;
    dispatch(MAV_CMD_SROT_FLARE_ORDER, next);
    flare_order::get(digits, nonce, stamp);
    check(digits == 123 && nonce == 43 && stamp == 3400,
          "new_nonce_latches_new_order");

    const float invalid[7] = {1, 1, 3, 0, 0, 0, 44};
    s_received_ms = 3600;
    check(dispatch(MAV_CMD_SROT_FLARE_ORDER, invalid) == MAV_RESULT_DENIED,
          "invalid_order_denied");
    flare_order::get(digits, nonce, stamp);
    check(digits == 123 && nonce == 43 && stamp == 3400,
          "invalid_order_cannot_replace_current");

    const float wrap[7] = {3, 2, 1, 0, 0, 0, 45};
    s_received_ms = UINT32_MAX - 10;
    host_millis = 5;
    dispatch(MAV_CMD_SROT_FLARE_ORDER, wrap);
    s_received_ms = 10;
    host_millis = 15;
    dispatch(MAV_CMD_SROT_FLARE_ORDER, wrap);
    flare_order::get(digits, nonce, stamp);
    check(digits == 321 && nonce == 45 && stamp == UINT32_MAX - 10 &&
          uint32_t(host_millis - stamp) == 26,
          "duplicate_across_clock_wrap_keeps_age");

    return failed ? 1 : 0;
}
