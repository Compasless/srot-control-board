// Who gets the packed form of the named values, and when it ends: the real sender, the real
// SET_MESSAGE_INTERVAL, and the end of the real telemetry pass. The layout itself is checked
// from the other side, in arati_ws (test_packed_names_match_the_board.py).
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
#include "Arduino.h"
#include "config.h"
#include "comms/packed_names.h"
#include "common/mavlink.h"
#define MAV_SYSTEM_ID 1
#define MAV_COMPONENT_ID 1

using mav_stream::PackedNames;
static bool companion = false;
static uint32_t esp_random() { return 0x51230000; }       // a zero low half is not an epoch
namespace mav_commands { static bool companionLinkOk() { return companion; } }
static std::vector<mavlink_message_t> sent, radio;
namespace mav {
static int waiting = 0;
static int pending() { return waiting; }
static bool tx(const mavlink_message_t& m) { sent.push_back(m); return true; }
static void tapOnly(const mavlink_message_t& m) { radio.push_back(m); }
}
#include "packed_values.inc"

static unsigned count(uint32_t id) {
    unsigned n = 0;
    for (const auto& m : sent) n += m.msgid == id;
    return n;
}
static void pass(uint32_t now) {
    host_millis = now;
    sendNamed(now, "KILL", 0);
    sendNamed(now, "LEAK", 1);
    endOfPass(now);
}

int main() {
    pass(1000);
    assert(count(MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) == 2 && count(MAVLINK_MSG_ID_TUNNEL) == 0);
    assert(getMessageInterval(MAVLINK_MSG_ID_TUNNEL) == -1);

    // Asked for: one pass tells the names, the next carries both values in one message.
    assert(setMessageInterval(MAVLINK_MSG_ID_TUNNEL, 1000000));
    assert(getMessageInterval(MAVLINK_MSG_ID_TUNNEL) > 0);
    companion = true;
    pass(1010);
    sent.clear();
    pass(1020);
    assert(count(MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) == 0 && count(MAVLINK_MSG_ID_TUNNEL) == 1);
    mavlink_tunnel_t t;
    mavlink_msg_tunnel_decode(&sent[0], &t);
    uint16_t epoch;
    memcpy(&epoch, t.payload, 2);
    assert(t.payload_type == PackedNames::VALUES && t.payload_length == 16 && epoch != 0);
    // The radio link is still offered every one by name.
    assert(radio.size() == 2 && radio[0].msgid == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);

    // What waits in the buffer delays the next attitude: past 5 ms of wire nothing more is let
    // in, whether it stands in the buffer or in the frame being packed.
    mav::waiting = 61;
    assert(!linkQuiet());
    mav::waiting = 60;
    assert(linkQuiet());
    sendNamed(1025, "KILL", 0);
    assert(!linkQuiet());
    mav::waiting = 0;
    endOfPass(1025);
    unsigned fields = 0;
    for (sent.clear(); linkQuiet(); ++fields) sendNamed(1026, "KILL", 0);
    assert(fields == 11);                                  // one frame of 61 bytes a pass, not a buffer full
    endOfPass(1026);

    // It lasts while the companion is there, and ends once it has gone.
    pass(60000);
    assert(getMessageInterval(MAVLINK_MSG_ID_TUNNEL) > 0);
    companion = false;
    pass(60010);
    sent.clear();
    pass(60020);
    assert(count(MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) == 2 && count(MAVLINK_MSG_ID_TUNNEL) == 0);

    // A tool with no heartbeat of its own gets it for a while. Then plain again.
    assert(setMessageInterval(MAVLINK_MSG_ID_TUNNEL, 1000000));
    pass(60030);
    assert(getMessageInterval(MAVLINK_MSG_ID_TUNNEL) > 0);
    pass(60020 + GCS_FAILSAFE_MS + 1);
    assert(getMessageInterval(MAVLINK_MSG_ID_TUNNEL) == -1);

    // Turned off by request; and the other streams keep their own rules.
    assert(setMessageInterval(MAVLINK_MSG_ID_TUNNEL, 1000000));
    assert(setMessageInterval(MAVLINK_MSG_ID_TUNNEL, -1));
    assert(getMessageInterval(MAVLINK_MSG_ID_TUNNEL) == -1);
    assert(!setMessageInterval(MAVLINK_MSG_ID_HEARTBEAT, -1));
    assert(!setMessageInterval(9999, 1000000));
    puts("packed_values: asked for, kept while the companion is there, plain for everyone else");
}
