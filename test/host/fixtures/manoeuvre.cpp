#include <cassert>
#include <vector>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "move_token.h"
#include <cstdio>
SystemState g_state;
Params g_params{};
static bool accept_tx = true;
static bool block_retirement = false;
static std::vector<mavlink_command_ack_t> sent;
namespace mav {
bool txReliable(const mavlink_message_t& message, uint32_t) {
    if (!accept_tx) return false;
    mavlink_command_ack_t ack;
    mavlink_msg_command_ack_decode(&message, &ack);
    sent.push_back(ack);
    if (block_retirement) { g_state.mtx_control->fail_next = 1; block_retirement = false; }
    return true;
}
}
namespace mav_stream {
void queueStatusText(uint8_t, const char*) {}
}
#define MAV_CMD_SROT_MOVE 31000
static uint8_t s_cmd_src_sys = 255, s_cmd_src_comp = 191;
static uint8_t depth_result = MAV_RESULT_ACCEPTED;
static uint8_t manoeuvreDepthGate(float) { return depth_result; }
#include "manoeuvre_admission.inc"
#include "manoeuvre_reporting.inc"

static void ready() {
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    g_state.control.armed = true;
    g_state.control.kill_inhibit = false;
    g_state.control.failsafe_surface = false;
}
int main() {
    g_state.initMutexes();
    g_params.stunt_spin_cnt = 1;
    g_params.headroom_depth = 1;
    ready();
    g_state.control.armed = false;
    assert(startManoeuvre(MAV_CMD_USER_1, 1) == MAV_RESULT_TEMPORARILY_REJECTED);
    ready(); g_state.control.mode = FlightMode::SURFACE;
    assert(startManoeuvre(MAV_CMD_USER_1, 1) == MAV_RESULT_TEMPORARILY_REJECTED);
    ready(); depth_result = MAV_RESULT_DENIED;
    assert(startManoeuvre(MAV_CMD_USER_1, 1) == MAV_RESULT_DENIED);
    depth_result = MAV_RESULT_ACCEPTED;
    g_state.mtx_control->fail_next = 1;
    assert(startManoeuvre(MAV_CMD_USER_1, 1) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(startManoeuvre(MAV_CMD_USER_1, 1) == MAV_RESULT_IN_PROGRESS);
    const auto seq = g_state.control.manoeuvre.seq;
    assert(startManoeuvre(MAV_CMD_USER_1, 1) == MAV_RESULT_IN_PROGRESS);
    assert(g_state.control.manoeuvre.seq == seq);
    assert(startManoeuvre(MAV_CMD_USER_2, 1) == MAV_RESULT_TEMPORARILY_REJECTED);
    updateManoeuvre(10);
    assert(sent.back().result == MAV_RESULT_IN_PROGRESS && sent.back().progress == 0);
    g_state.control.manoeuvre.started = true;
    updateManoeuvre(11);
    assert(sent.back().progress == 1);
    g_state.control.manoeuvre.finish(MoveOutcome::REACHED, ManoeuvreReason::NONE);
    accept_tx = false;
    updateManoeuvre(12);
    assert(g_state.control.manoeuvre.pending);
    accept_tx = true;
    block_retirement = true;
    updateManoeuvre(13);
    assert(g_state.control.manoeuvre.pending);
    const auto terminal_count = sent.size();
    updateManoeuvre(14);
    assert(sent.size() == terminal_count && !g_state.control.manoeuvre.pending);
    assert(sent.back().command == MAV_CMD_USER_1 && sent.back().result == MAV_RESULT_ACCEPTED);
    assert(sent.back().target_system == 255 && sent.back().target_component == 191);
    const auto before = sent.size();
    updateManoeuvre(14);
    assert(sent.size() == before);
    assert(repeatManoeuvreAck(255, 191, MAV_CMD_USER_1, 1));
    assert(!repeatManoeuvreAck(255, 190, MAV_CMD_USER_1, 1));
    assert(!repeatManoeuvreAck(255, 191, MAV_CMD_USER_1, 2));

    for (auto reason : {ManoeuvreReason::DISARM, ManoeuvreReason::MODE_CHANGE,
                        ManoeuvreReason::POWER, ManoeuvreReason::FAILSAFE}) {
        ready();
        assert(startManoeuvre(MAV_CMD_USER_4, 1) == MAV_RESULT_IN_PROGRESS);
        if (reason == ManoeuvreReason::DISARM) g_state.control.armed = false;
        if (reason == ManoeuvreReason::MODE_CHANGE) g_state.control.mode = FlightMode::MANUAL;
        if (reason == ManoeuvreReason::POWER) g_state.control.kill_inhibit = true;
        if (reason == ManoeuvreReason::FAILSAFE) g_state.control.failsafe_surface = true;
        updateManoeuvre(100);
        assert(!g_state.control.manoeuvre.pending && sent.back().result_param2 == (int)reason);
    }
    ready();
    assert(startManoeuvre(MAV_CMD_USER_3, 1) == MAV_RESULT_IN_PROGRESS);
    updateManoeuvre(g_state.control.manoeuvre.admitted_ms + 600000);
    assert(sent.back().result == MAV_RESULT_FAILED && sent.back().result_param2 == 1);
    assert(g_state.control.mode == FlightMode::STABILIZE);
    // The relay tune takes over a mode a person is flying, never a running move.
    for (auto mode : {FlightMode::AUTO, FlightMode::PATTERN, FlightMode::STUNT, FlightMode::SURFACE}) {
        ready(); g_state.control.mode = mode;
        assert(!relayTuneMayStart(g_state.control));
    }
    for (auto mode : {FlightMode::STABILIZE, FlightMode::DEPTH_HOLD, FlightMode::MANUAL, FlightMode::AUTOTUNE}) {
        ready(); g_state.control.manoeuvre.pending = false; g_state.control.mode = mode;
        assert(relayTuneMayStart(g_state.control));
        g_state.control.manoeuvre.pending = true;
        assert(!relayTuneMayStart(g_state.control));
    }
    puts("USER admission, duplicate, progress, terminal TX retry, address, replay, interruption and deadline PASS");
}
