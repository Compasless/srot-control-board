// A telemetry name shorter than ten characters goes on the wire padded with zeros.
//
// mavlink_msg_named_value_float_pack copies ten bytes from the pointer it is given.
// Handed a shorter string it reads past the terminator: undefined behaviour, and
// whatever follows the string in memory is transmitted after the name.
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "common/mavlink.h"

#define MAV_SYSTEM_ID 1
#define MAV_COMPONENT_ID 1

static mavlink_message_t g_sent;
#include "comms/packed_names.h"
using mav_stream::PackedNames;
namespace mav {
static int pending() { return 0; }
static bool tx(const mavlink_message_t& m) { g_sent = m; return true; }
static void tapOnly(const mavlink_message_t&) {}
}

#include "send_named.inc"

static void nameOnWire(char out[10]) {
    mavlink_named_value_float_t v;
    mavlink_msg_named_value_float_decode(&g_sent, &v);
    memcpy(out, v.name, 10);
}

int main() {
    char wire[10];

    // What follows the terminator must not be sent. 'X' stands for whatever the
    // linker placed after a string literal.
    char block[16];
    memset(block, 'X', sizeof(block));
    memcpy(block, "KILL", 5);
    sendNamed(7, block, 1.0f);
    nameOnWire(wire);
    assert(memcmp(wire, "KILL", 4) == 0);
    for (int i = 4; i < 10; i++) assert(wire[i] == 0);

    // A ten-character name uses every byte and has no terminator on the wire.
    sendNamed(7, "KILL_FAULT", 0.0f);
    nameOnWire(wire);
    assert(memcmp(wire, "KILL_FAULT", 10) == 0);

    // A longer one is cut at ten, not read to its end.
    memset(block, 'Y', sizeof(block));
    block[15] = 0;
    sendNamed(7, block, 0.0f);
    nameOnWire(wire);
    for (int i = 0; i < 10; i++) assert(wire[i] == 'Y');

    mavlink_named_value_float_t v;
    mavlink_msg_named_value_float_decode(&g_sent, &v);
    assert(v.time_boot_ms == 7);
    puts("named_value: names are padded, never read past their end");
    return 0;
}
