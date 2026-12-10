// A SROT_MOVE reply names the request it answers, in one frame, on both transports.
//
// Drives the real entry point (onCommandLong / onCommandInt), the real non-finite
// guard, the real MOVE case, the real reply helpers, the real snapshot and move
// tracker, and the real bridge with its LoRa tap. Only hardware I/O is shimmed.
#include <vector>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "control/movement.h"
#include "move_token.h"
SystemState g_state;
Params g_params{};
bool companionConfigured();
#include "companion_link.inc"
namespace mixer { uint8_t activeOutputMask() { return 0xff; } }
volatile uint32_t g_stack_hw[6]{};
#define MAV_CMD_SROT_MOVE 31000
namespace mav_stream {
static void sendNamed(uint32_t t,const char* name,float v) {
    mavlink_message_t m;
    mavlink_msg_named_value_float_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, t, name, v);
    mav::tx(m);
}
void queueStatusText(uint8_t,const char*) {}
void sendStatusText(uint8_t,const char*) {}
#include "move_reporting.inc"
}
static uint64_t esp_timer_get_time() { return uint64_t(host_millis) * 1000; }
void vTaskDelay(TickType_t) { ++host_millis; }
#include "request_replies.inc"
static uint8_t s_cmd_src_sys=0, s_cmd_src_comp=0;
#include "mode_admission.inc"
#include "move_command_validation.inc"
#include "dispatch_guard.inc"
#include "mode_command.inc"
#include "move_command.inc"
    default: return MAV_RESULT_UNSUPPORTED;
    }
}
#include "command_handlers.inc"
static unsigned param_writes=0;
#include "param_target.inc"
    ++param_writes;
}
#include "mode_handler.inc"

// Everything the board sent, as a LoRa client receives it: one popped entry is
// one frame, so a token read here arrived with its result or not at all.
static std::vector<mavlink_command_ack_t> radio;
static std::vector<mavlink_named_value_float_t> radio_named;
static void drainRadio() {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN]; uint16_t n;
    while ((n = mav::loraTapPop(buf, sizeof buf))) {
        mavlink_message_t m; mavlink_status_t st; bool got=false;
        for (uint16_t i=0;i<n;++i) got |= mavlink_parse_char(MAVLINK_COMM_1, buf[i], &m, &st);
        assert(got);
        if (m.msgid==MAVLINK_MSG_ID_COMMAND_ACK) {
            mavlink_command_ack_t a; mavlink_msg_command_ack_decode(&m,&a); radio.push_back(a);
        } else if (m.msgid==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) {
            mavlink_named_value_float_t v; mavlink_msg_named_value_float_decode(&m,&v);
            radio_named.push_back(v);
        }
    }
}
static int token(const mavlink_command_ack_t& a) { return a.result_param2 >> SROT_MOVE_TOKEN_SHIFT; }
static int detail(const mavlink_command_ack_t& a) { return a.result_param2 & SROT_MOVE_DETAIL_MASK; }

static void moveLong(uint8_t sys,uint8_t comp,float p6,float type=0) {
    mavlink_message_t m;
    mavlink_msg_command_long_pack(sys, comp, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID,
        MAV_CMD_SROT_MOVE, 0, type, 2, .3f, 0, 5, p6, 0);
    onCommandLong(m);
}
static void moveInt(uint8_t sys,uint8_t comp,int32_t y) {
    mavlink_message_t m;
    mavlink_msg_command_int_pack(sys, comp, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID, 0,
        MAV_CMD_SROT_MOVE, 0, 0, 0, 2, .3f, 0, 5, y, 0);
    onCommandInt(m);
}
static void track(uint32_t now) {
    mav_stream::Snap s; mav_stream::snapshot(s); mav_stream::updateMove(s, now);
}

int main() {
    g_state.initMutexes(); host_millis=100;
    mav::loraTapEnable(true);

    // Immediate rejection (disarmed): the reply carries the token and the requester.
    moveLong(42,195,7); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_TEMPORARILY_REJECTED);
    assert(token(radio[0])==7 && radio[0].target_system==42 && radio[0].target_component==195);
    // A token-less reply also names its requester.
    radio.clear(); moveLong(42,195,0); drainRadio();
    assert(radio.size()==1 && radio[0].result_param2==0);
    assert(radio[0].target_system==42 && radio[0].target_component==195);

    // Foreign system/component requests get no dispatch or expiry/cancel ACK.
    for (auto target : {std::pair<int,int>{2,1}, {1,250}}) {
        mavlink_message_t m;
        const uint32_t seq=g_state.control.mv_seq;
        mavlink_msg_command_long_pack(42,195,&m,target.first,target.second,
            MAV_CMD_SROT_MOVE,0,0,2,.3f,0,5,0,0);
        radio.clear(); onCommandLong(m); ackRequest(m,MAV_RESULT_CANCELLED); drainRadio();
        assert(radio.empty() && g_state.control.mv_seq==seq);
        mavlink_msg_command_int_pack(42,195,&m,target.first,target.second,0,
            MAV_CMD_SROT_MOVE,0,0,0,2,.3f,0,5,0,0);
        onCommandInt(m); ackRequest(m,MAV_RESULT_TEMPORARILY_REJECTED); drainRadio();
        assert(radio.empty() && g_state.control.mv_seq==seq);
        mavlink_msg_param_set_pack(42,195,&m,target.first,target.second,"A",1,MAV_PARAM_TYPE_REAL32);
        onParamSet(m); assert(param_writes==0);
    }
    // Reuse the buffer after PARAM_SET to exercise MAVLink 2 trailing-zero truncation.
    for (uint8_t component : {uint8_t(0),uint8_t(MAV_COMPONENT_ID)}) {
        mavlink_message_t m;
        mavlink_msg_command_long_pack(42,195,&m,0,component,
            MAV_CMD_COMPONENT_ARM_DISARM,0,0,0,0,0,0,0,0);
        radio.clear(); onCommandLong(m); drainRadio();
        assert(radio.size()==1 && radio[0].target_system==42 && radio[0].target_component==195);
        mavlink_msg_param_set_pack(42,195,&m,0,component,"A",1,MAV_PARAM_TYPE_REAL32);
        onParamSet(m);
    }
    assert(param_writes==2);
    // SET_MODE retains the full uint32 wire value and addresses every result.
    for (uint32_t mode : {uint32_t(99),uint32_t(256),UINT32_MAX}) {
        mavlink_message_t m;
        const auto before=g_state.control.mode;
        mavlink_msg_set_mode_pack(42,195,&m,1,0,mode);
        radio.clear(); onSetMode(m); drainRadio();
        assert(radio.size()==1 && radio[0].command==MAV_CMD_DO_SET_MODE);
        assert(radio[0].result==MAV_RESULT_DENIED && radio[0].target_system==42 &&
               radio[0].target_component==195 && g_state.control.mode==before);
    }
    mavlink_message_t mode_request;
    mavlink_msg_set_mode_pack(42,195,&mode_request,2,0,(uint32_t)FlightMode::ACRO);
    radio.clear(); onSetMode(mode_request); ackRequest(mode_request,MAV_RESULT_CANCELLED); drainRadio();
    assert(radio.empty());
    mavlink_msg_set_mode_pack(42,195,&mode_request,0,0,(uint32_t)FlightMode::ACRO);
    g_state.mtx_control->fail_next=1;
    onSetMode(mode_request); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_TEMPORARILY_REJECTED);
    radio.clear(); onSetMode(mode_request); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_ACCEPTED &&
           g_state.control.mode==FlightMode::ACRO);
    radio.clear(); ackRequest(mode_request,MAV_RESULT_CANCELLED); drainRadio();
    assert(radio.size()==1 && radio[0].command==MAV_CMD_DO_SET_MODE && radio[0].result==MAV_RESULT_CANCELLED);
    g_state.control.failsafe_surface=true;
    assert(setMode((uint32_t)FlightMode::MANUAL)==MAV_RESULT_DENIED);
    assert(setMode((uint32_t)FlightMode::SURFACE)==MAV_RESULT_ACCEPTED);
    g_state.control.failsafe_surface=false;
    g_state.cal.motor_detect.start_pending=true;
    assert(setMode((uint32_t)FlightMode::MOTOR_DETECT)==MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.cal.motor_detect.start_pending=false;
    g_state.mtx_cal->fail_next=1;
    assert(setMode((uint32_t)FlightMode::MOTOR_DETECT)==MAV_RESULT_TEMPORARILY_REJECTED);
    for (float mode : {-.5f, .5f, 256.0f, 1.0e30f, NAN, INFINITY}) {
        float params[7]={0,mode,0,0,0,0,0};
        assert(dispatchCommand(MAV_CMD_DO_SET_MODE,params)==MAV_RESULT_DENIED);
    }
    float mode_params[7]={0,(float)FlightMode::MANUAL,0,0,0,0,0};
    g_state.mtx_control->fail_next=1;
    assert(dispatchCommand(MAV_CMD_DO_SET_MODE,mode_params)==MAV_RESULT_TEMPORARILY_REJECTED);
    assert(dispatchCommand(MAV_CMD_DO_SET_MODE,mode_params)==MAV_RESULT_ACCEPTED);

    // The real entry point refuses a non-finite param6 before the MOVE case, and a
    // value that is not a token is refused by the case. Neither starts a move.
    g_state.control.armed=true;
    const uint32_t before=g_state.control.mv_seq;
    for (float bad : {NAN, INFINITY, 1.5f, -3.0f, (float)(SROT_MOVE_TOKEN_MAX+1)}) {
        radio.clear(); moveLong(255,191,bad); drainRadio();
        assert(radio.size()==1 && radio[0].result==MAV_RESULT_DENIED);
        assert(radio[0].result_param2==0 && g_state.control.mv_seq==before);
    }
    // The largest token survives the float and the shift.
    radio.clear(); moveLong(255,191,(float)SROT_MOVE_TOKEN_MAX); drainRadio();
    assert(radio[0].result==MAV_RESULT_IN_PROGRESS && token(radio[0])==SROT_MOVE_TOKEN_MAX);
    assert(radio[0].result_param2>0);
    const uint32_t admitted=g_state.control.mv_seq;
    radio.clear(); moveLong(255,191,(float)SROT_MOVE_TOKEN_MAX); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_IN_PROGRESS);
    assert(g_state.control.mv_seq==admitted);
    radio.clear(); moveLong(42,195,21); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_TEMPORARILY_REJECTED);
    assert(token(radio[0])==21 && g_state.control.mv_seq==admitted);
    track(1000); radio.clear(); drainRadio();

    // A, then B from the same recipient before A resolves. A's CANCELLED is sent
    // AFTER B was accepted; each frame still says whose it is.
    moveLong(255,191,7); track(1300); radio.clear(); drainRadio(); radio.clear();
    moveLong(255,191,9); track(1700); drainRadio();
    assert(radio.size()==3);
    assert(radio[0].result==MAV_RESULT_IN_PROGRESS && token(radio[0])==9);   // B accepted
    assert(radio[1].result==MAV_RESULT_CANCELLED && token(radio[1])==7);     // A, late
    assert(radio[2].result==MAV_RESULT_IN_PROGRESS && token(radio[2])==9);   // B progress
    for (auto& a : radio) assert(a.target_system==255 && a.target_component==191);
    // B's terminal keeps the existing detail in the low byte.
    { StateLock lk(g_state.mtx_control, 5);
      g_state.control.mv_done_seq=g_state.control.mv_seq;
      g_state.control.mv_done_outcome=MoveOutcome::REACHED; }
    radio.clear(); track(2100); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_ACCEPTED);
    assert(token(radio[0])==9 && detail(radio[0])==SROT_MOVE_DETAIL_REACHED);

    // A late retry gets the same terminal ACK without starting another move.
    const uint32_t completed=g_state.control.mv_seq;
    radio.clear(); moveLong(255,191,9); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_ACCEPTED);
    assert(token(radio[0])==9 && detail(radio[0])==SROT_MOVE_DETAIL_REACHED);
    assert(g_state.control.mv_seq==completed);
    // Two recipients may pick the same new token.
    radio.clear(); moveLong(255,191,13); track(2500); drainRadio(); radio.clear();
    moveLong(42,195,13); track(2900); drainRadio();
    assert(radio.size()==3);
    assert(radio[0].result==MAV_RESULT_IN_PROGRESS && radio[0].target_system==42 && token(radio[0])==13);
    assert(radio[1].result==MAV_RESULT_CANCELLED && radio[1].target_system==255 && token(radio[1])==13);
    assert(radio[2].result==MAV_RESULT_IN_PROGRESS && radio[2].target_system==42 && token(radio[2])==13);

    // COMMAND_INT carries the token in y.
    g_state.control.mv_done_seq=g_state.control.mv_seq;
    g_state.control.mv_done_outcome=MoveOutcome::TIMED_OUT;
    radio.clear(); moveInt(255,191,11); drainRadio();
    assert(radio[0].result==MAV_RESULT_IN_PROGRESS && token(radio[0])==11);
    g_state.control.mv_done_seq=g_state.control.mv_seq;
    g_state.control.mv_done_outcome=MoveOutcome::REACHED;
    radio.clear(); track(3300); drainRadio();
    assert(radio.size()==2);
    assert(token(radio[0])==13 && detail(radio[0])==SROT_MOVE_DETAIL_TIMED_OUT);
    assert(token(radio[1])==11 && detail(radio[1])==SROT_MOVE_DETAIL_REACHED);

    // A queued request the inbox cancels or expires is answered through the same
    // helper (the inbox case checks the call): token and requester, no dispatch.
    { mavlink_message_t m;
      mavlink_msg_command_long_pack(42, 195, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID,
          MAV_CMD_SROT_MOVE, 0, 0, 2, .3f, 0, 5, 5, 0);
      radio.clear(); ackRequest(m, MAV_RESULT_CANCELLED); drainRadio();
      assert(radio.size()==1 && radio[0].result==MAV_RESULT_CANCELLED);
      assert(token(radio[0])==5 && radio[0].target_system==42 && radio[0].target_component==195);
      // Another command's param6 is never read as a token.
      mavlink_msg_command_long_pack(42, 195, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID,
          MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 5, 0);
      radio.clear(); ackRequest(m, MAV_RESULT_CANCELLED); drainRadio();
      assert(radio.size()==1 && radio[0].result_param2==0 && radio[0].target_system==42 && radio[0].target_component==195); }

    // The capability reaches a radio client; ordinary telemetry still does not.
    radio_named.clear();
    mav_stream::sendMoveCapability(5000);
    static constexpr char other[10] = "DEM_FWD";
    mav_stream::sendNamed(5000, other, 0.5f);
    drainRadio();
    assert(radio_named.size()==1 && !strncmp(radio_named[0].name,"MOVE_CAP",10));
    assert(((int)radio_named[0].value & SROT_MOVE_CAP_TOKEN) != 0);
    radio_named.clear(); host_millis = 6000;
    static constexpr char active_frame[10] = "FRAME_ACT";
    mav_stream::sendNamed(host_millis, active_frame, 4); drainRadio();
    assert(radio_named.size() == 1 && radio_named.back().value == 4);
    host_millis = 7000;
    mav_stream::sendNamed(host_millis, active_frame, 4); drainRadio();
    assert(radio_named.size() == 1);
    mav_stream::sendNamed(host_millis, active_frame, 3); drainRadio();
    assert(radio_named.size() == 2 && radio_named.back().value == 3);
    host_millis = 12000;
    mav_stream::sendNamed(host_millis, active_frame, 3); drainRadio();
    assert(radio_named.size() == 3);

    // A named companion cannot start a fresh move using only Bondor's heartbeat.
    g_params.fs_gcs_enable = 1;
    g_params.fs_gcs_sysid = 255; g_params.fs_gcs_compid = 191;
    g_state.control.armed = true;
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    stampLink(s_gcs_last_ms, s_gcs_seen, host_millis);
    assert(gcsLinkOk() && !companionLinkOk());
    const uint32_t old = g_state.control.mv_seq;
    radio.clear(); moveLong(255,191,101); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_TEMPORARILY_REJECTED &&
           token(radio[0])==101 && radio[0].target_component==191 && g_state.control.mv_seq==old);
    stampLink(s_companion_last_ms, s_companion_seen, host_millis-GCS_FAILSAFE_MS);
    assert(companionLost());
    radio.clear(); moveLong(255,191,102); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_TEMPORARILY_REJECTED &&
           token(radio[0])==102 && g_state.control.mv_seq==old);
    radio.clear(); moveLong(255,190,103); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_IN_PROGRESS &&
           token(radio[0])==103 && g_state.control.mv_src_comp==190);
    track(host_millis);
    stampLink(s_companion_last_ms, s_companion_seen, host_millis);
    radio.clear(); drainRadio(); radio.clear();
    moveLong(255,191,104); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_IN_PROGRESS);
    const uint32_t accepted = g_state.control.mv_seq;
    track(host_millis); drainRadio(); radio.clear();
    host_millis += GCS_FAILSAFE_MS;
    moveLong(255,191,104); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_IN_PROGRESS &&
           g_state.control.mv_seq==accepted);
    g_state.control.mv_done_seq = accepted;
    g_state.control.mv_done_outcome = MoveOutcome::CANCELLED;
    radio.clear(); track(host_millis); drainRadio();
    assert(radio.size()==1 && radio[0].result==MAV_RESULT_CANCELLED &&
           token(radio[0])==104 && radio[0].target_component==191);
    puts("move_token: immediate rejection, addressed token-less reply, component/system filters, non-finite and invalid tokens, delayed same-recipient ACK, two recipients, COMMAND_INT, detail byte, LoRa route, capability");
}
