#include <cassert>
#include <cstdio>
#include <vector>
#include <string>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "comms/manual_axes.h"
namespace mixer {
int activeFrameClass() { return 0; }
uint8_t activeOutputMask() { return 0xff; }
}
SystemState g_state;
Params g_params{};
volatile uint32_t g_stack_hw[6]{};
#include "comms/packed_names.h"
namespace mav_stream {
static std::vector<std::string> notices;
void queueStatusText(uint8_t,const char* text) { notices.emplace_back(text); }
#include "pilot_reporting.inc"
}
void vTaskDelay(TickType_t) { ++host_millis; }
static uint32_t s_received_ms=0;
static unsigned button_actions=0;
static constexpr int JS_NONE=0;
static float s_test_gain=1;
static float pilotGain() { return s_test_gain; }
static void runButtonFunction(int function) {
    assert(!g_state.mtx_control->held && function==2);
    ++button_actions;
}
#include "manual_control.inc"
static void manual(uint8_t system,uint8_t component,uint8_t target,int16_t x,uint16_t buttons,
                   uint32_t received=millis()) {
    mavlink_message_t message;
    mavlink_msg_manual_control_pack(system,component,&message,target,x,0,500,0,buttons,
                                   0,0,0,0,0,0,0,0,0,0);
    s_received_ms=received;
    onManualControl(message);
}
static void reset() {
    g_state.control=ControlState{};
    s_prev_buttons=0;
    s_manual_reject_seen=false;
    button_actions=0;
    mav_stream::notices.clear();
}
static mavlink_named_value_float_t report() {
    mav_stream::Snap snapshot;
    mav_stream::snapshot(snapshot);
    mav_stream::sendPilotSource(snapshot,millis());
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
    const auto length=mav::loraTapPop(bytes,sizeof(bytes));
    assert(length);
    mavlink_message_t message;
    mavlink_status_t status;
    bool received=false;
    for (unsigned i=0;i<length;++i) received |= mavlink_parse_char(MAVLINK_COMM_1,bytes[i],&message,&status);
    assert(received && message.msgid==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    mavlink_named_value_float_t value;
    mavlink_msg_named_value_float_decode(&message,&value);
    assert(!strncmp(value.name,"PILOT_SRC",10));
    return value;
}
int main() {
    g_state.initMutexes();
    // At half gain a pilot's stick is halved and the companion's thrust is not.
    s_test_gain=.5f;
    host_millis=100; manual(255,190,1,400,0);
    assert(g_state.control.sp_forward==.2f);
    reset();
    host_millis=200; manual(255,191,1,400,0);
    assert(g_state.control.sp_forward==.4f);
    reset();
    host_millis=300; manual(1,191,1,400,0);           // another system's 191 is not ours
    assert(g_state.control.sp_forward==.2f);
    reset(); s_test_gain=1;
    g_params.btn_func[0]=2;
    mav::loraTapEnable(true);
    host_millis=100;
    manual(255,190,2,400,1);
    assert(!g_state.control.pilot_source_valid && button_actions==0 && mav_stream::notices.empty());
    g_state.mtx_control->fail_next=1;
    manual(255,190,1,400,1);
    assert(!g_state.control.pilot_source_valid && button_actions==0);
    manual(255,190,0,400,1);
    assert(g_state.control.pilot_source_valid && g_state.control.pilot_src_comp==190);
    assert(g_state.control.sp_forward==.4f && button_actions==0);
    host_millis=120; manual(255,191,1,-400,0);
    host_millis=140; manual(255,190,1,400,1);
    host_millis=160; manual(255,191,1,-400,1);
    assert(g_state.control.sp_forward==.4f && g_state.control.sp_stamp_ms==140 && button_actions==0);
    host_millis=180; manual(255,190,1,400,0);
    host_millis=200; manual(255,190,1,400,1);
    assert(button_actions==1);
    for (unsigned i=0;i<50;++i) {
        host_millis=220+i*20; manual(255,191,1,-400,0);
        ++host_millis; manual(255,190,1,400,1);
    }
    assert(button_actions==1 && g_state.control.sp_forward==.4f);
    assert(mav_stream::notices.size()<=4);
    auto evidence=report();
    assert(evidence.value==float((255<<8)|190) && evidence.time_boot_ms==1201);
    host_millis=1300; g_state.mtx_control->fail_next=1; manual(255,190,1,0,0);
    assert(g_state.control.sp_stamp_ms==1201 && button_actions==1);
    host_millis=1320; manual(255,190,1,400,1);
    assert(button_actions==1);
    host_millis=1340; manual(255,190,1,400,0);
    host_millis=1360; manual(255,190,1,400,1);
    assert(button_actions==2);
    host_millis=1380; manual(255,190,1,0,0,1350);
    assert(g_state.control.sp_stamp_ms==1360);
    manual(255,190,1,0,0,1381);
    assert(g_state.control.sp_stamp_ms==1360);
    host_millis=1400; manual(255,190,1,400,1);
    assert(button_actions==2);
    host_millis=2399;
    evidence=report();
    assert(evidence.value==float((255<<8)|190) && evidence.time_boot_ms==1400);
    host_millis=2400;
    evidence=report();
    assert(isnan(evidence.value));
    host_millis=2500; manual(255,190,1,0,0,1499);
    assert(g_state.control.sp_stamp_ms==1400);
    manual(255,191,1,-400,1);
    assert(g_state.control.pilot_src_comp==191 && g_state.control.sp_forward==-.4f && button_actions==2);
    host_millis=2550; manual(255,191,1,-400,1);
    host_millis=2600; manual(255,191,1,-400,0);
    host_millis=2640; manual(255,191,1,-400,1);
    assert(button_actions==3);
    const auto stamp=g_state.control.sp_stamp_ms;
    g_state.mtx_control->fail_next=1;
    mav_stream::Snap busy;
    mav_stream::snapshot(busy);
    mav_stream::sendPilotSource(busy,millis());
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
    assert(!mav::loraTapPop(bytes,sizeof(bytes)) && g_state.control.sp_stamp_ms==stamp);

    reset();
    host_millis=UINT32_MAX-20; manual(42,195,1,0,0);
    host_millis=10; manual(255,190,1,500,1);
    assert(g_state.control.pilot_src_sys==42 && button_actions==0);
    host_millis=1000; manual(255,190,1,500,1);
    assert(g_state.control.pilot_src_sys==255 && button_actions==0);
    // A command received before AUTO's pilot handoff cannot acquire ownership.
    g_state.control.pilot_source_valid=false;
    g_state.control.pilot_resume_pending=true;
    g_state.control.pilot_resume_after_ms=2000;
    host_millis=2100; manual(42,195,1,0,1,2000);
    assert(!g_state.control.pilot_source_valid && g_state.control.pilot_resume_pending);
    manual(42,195,1,0,1);
    assert(g_state.control.pilot_source_valid && !g_state.control.pilot_resume_pending && button_actions==0);
    reset();
    host_millis=1000; manual(42,195,1,0,0);
    host_millis=3000000000u; manual(42,195,1,0,1);
    assert(g_state.control.sp_stamp_ms==host_millis && button_actions==0);
    puts("manual_control: target, source lease, held-button handover, contention, ordering, expiry, wrap, AUTO handoff and LoRa owner telemetry");
}
