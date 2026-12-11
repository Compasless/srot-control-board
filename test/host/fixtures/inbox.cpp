#include <functional>
#include <vector>
#include <map>
#include <cassert>
#include <cstdio>
#include "comms/command_inbox.h"
#include "config.h"
#include "state_types.h"
#include "rpm_config_validation.h"
#include "control/frames.h"   // params::set asks frames::selectable
#include "drivers/hull_pressure_gauge.h"
SystemState g_state;
static std::function<void()> preempt;
class Preferences {
    bool opened=false;
public:
    inline static std::map<std::string,float> stored;
    bool begin(const char*,bool) { assert(!opened); opened=true; return true; }
    void end() { assert(opened); opened=false; }
    float getFloat(const char* k,float fallback) {
        assert(opened);
        if (preempt) { auto hook=preempt; preempt=nullptr; hook(); }
        return stored.count(k) ? stored[k] : fallback;
    }
    size_t putFloat(const char* k,float v) { assert(opened); stored[k]=v; return 4; }
};
namespace params {
static float live=0;
struct Desc { const char* name; const char* nvskey; float* ptr; float def; uint8_t cal_id; };
static Desc s_table[]={{"A","A",&live,0,0}};
static constexpr uint16_t s_n = sizeof(s_table) / sizeof(s_table[0]);
static constexpr uint8_t CALP_NONE=0;
static Preferences s_prefs;
static int indexOf(const char* n) { return !strcmp(n,"A") ? 0 : -1; }
static bool calSet(uint8_t,float) { assert(false); return false; }
#include "params_pending.inc"
#include "param_value_valid.inc"
#include "params_set.inc"
}
namespace mav_stream {
static unsigned notices = 0, heartbeats = 0;
void sendStatusText(uint8_t, const char*) { ++notices; }
void sendHeartbeatNow() { ++heartbeats; }
}
namespace arming { bool canArm(const char**) { return true; } }
namespace mav_commands {
static std::vector<uint32_t> handled;
static uint32_t gcs_stamp=0;
static bool refill=false;
static std::vector<uint16_t> cancelled;
static void ackRequest(const mavlink_message_t& m,uint8_t result) {
    if (m.msgid != MAVLINK_MSG_ID_COMMAND_LONG) return;   // only a command is answered
    assert(result == MAV_RESULT_CANCELLED);
    cancelled.push_back(mavlink_msg_command_long_get_command(&m));
}
static void feedGcsAt(uint32_t t) { gcs_stamp=t; }
static void handle(const mavlink_message_t& m,uint32_t received) {
    handled.push_back(received);
    assert(m.sysid==255 && m.compid==190);
    if (m.msgid==MAVLINK_MSG_ID_PARAM_SET) {
        mavlink_param_set_t p; mavlink_msg_param_set_decode(&m,&p);
        assert(p.target_system==1 && p.target_component==1);
        bool persisted=false; assert(params::set("A",p.param_value,&persisted,nullptr) && persisted);
    }
    if (refill) assert(command_inbox::push(m,received,command_inbox::Origin::LORA));
}
#include "inbox_dispatch.inc"
#include "inbox_arming.inc"
}
int main() {
    g_state.initMutexes();
    host_millis=100;
    mavlink_message_t m;
    mavlink_msg_param_set_pack(255,190,&m,1,1,"A",2.0f,MAV_PARAM_TYPE_REAL32);
    preempt=[&] {
        // Simulate LoRa receiving a write while the USB owner's Preferences
        // session is open. The real enqueue path cannot dispatch or close it.
        assert(mav_commands::enqueueLoRa(m,host_millis));
        assert(mav_commands::handled.empty());
    };
    bool persisted=false;
    assert(params::set("A",1.0f,&persisted,nullptr) && persisted);
    assert(params::live==1 && Preferences::stored["A"]==1);
    mav_commands::serviceInbox();
    assert(params::live==2 && Preferences::stored["A"]==2);
    assert(mav_commands::handled.size()==1);
    mav_commands::handled.clear();
    mavlink_msg_heartbeat_pack(255,190,&m,0,0,0,0,0);
    for (unsigned i=0;i<command_inbox::CAPACITY;++i)
        assert(mav_commands::enqueueLoRa(m,host_millis+i));
    assert(!mav_commands::enqueueLoRa(m,host_millis)); // full: nothing acknowledged/executed
    host_millis+=10; mav_commands::refill=true;
    mav_commands::serviceInbox();
    assert(mav_commands::handled.size()==command_inbox::CAPACITY); // bounded despite refills
    mav_commands::refill=false; mav_commands::serviceInbox();
    assert(mav_commands::handled.size()==2*command_inbox::CAPACITY);
    mav_commands::handled.clear();
    host_millis=5000; assert(mav_commands::enqueueLoRa(m,4500));
    mav_commands::serviceInbox(); assert(mav_commands::gcs_stamp==4500);
    assert(mav_commands::handled[0]==4500); // receive time, not dispatch time
    mav_commands::handled.clear();
    assert(mav_commands::enqueueLoRa(m,host_millis-MANUAL_FRESH_MS));
    mav_commands::serviceInbox();
    assert(mav_commands::handled.empty() && mav_stream::notices==1);
    // Unsigned wrap retains the same existing age budget.
    host_millis=40; assert(mav_commands::enqueueLoRa(m,UINT32_MAX-20));
    mav_commands::serviceInbox(); assert(mav_commands::handled.size()==1);
    mav_commands::handled.clear();
    for (unsigned i=0;i<command_inbox::CAPACITY;++i)
        assert(mav_commands::enqueueLoRa(m,host_millis));
    // A foreign component's DISARM cannot take the priority slot or cancel intent.
    mavlink_msg_command_long_pack(255,190,&m,1,250,MAV_CMD_COMPONENT_ARM_DISARM,0,0,0,0,0,0,0,0);
    assert(!mav_commands::enqueueLoRa(m,host_millis));
    mavlink_msg_command_int_pack(255,190,&m,1,250,0,MAV_CMD_COMPONENT_ARM_DISARM,
                                  0,0,0,0,0,0,0,0,0);
    assert(!mav_commands::enqueueLoRa(m,host_millis));
    mavlink_msg_command_long_pack(255,190,&m,1,1,MAV_CMD_COMPONENT_ARM_DISARM,0,0,0,0,0,0,0,0);
    assert(mav_commands::enqueueLoRa(m,host_millis+1));
    host_millis += 2;
    mav_commands::serviceInbox();
    assert(mav_commands::handled.front()==host_millis-1); // priority slot despite full FIFO
    mav_commands::serviceInbox();
    mavlink_msg_command_long_pack(255,190,&m,1,1,MAV_CMD_COMPONENT_ARM_DISARM,0,1,0,0,0,0,0,0);
    assert(mav_commands::enqueueLoRa(m,host_millis));
    mavlink_msg_command_long_pack(255,190,&m,1,1,MAV_CMD_COMPONENT_ARM_DISARM,0,0,0,0,0,0,0,0);
    assert(mav_commands::enqueueLoRa(m,host_millis));
    mav_commands::serviceInbox();
    assert(mav_commands::cancelled.size()==1 && mav_commands::cancelled[0]==MAV_CMD_COMPONENT_ARM_DISARM);
    mavlink_msg_heartbeat_pack(255, 190, &m, 0, 0, 0, 0, 0);
    for (unsigned i = 0; i < command_inbox::CAPACITY; ++i)
        assert(mav_commands::enqueueLoRa(m, host_millis));
    mavlink_msg_command_long_pack(255, 190, &m, 1, 1, MAV_CMD_COMPONENT_ARM_DISARM,
                                  0, 0, NAN, 0, 0, 0, 0, 0);
    assert(!mav_commands::enqueueLoRa(m, host_millis));
    mavlink_msg_command_int_pack(255, 190, &m, 1, 1, 0, MAV_CMD_COMPONENT_ARM_DISARM,
                                 0, 0, 0, 0, 0, 0, 0, 0, 0);
    assert(mav_commands::enqueueLoRa(m, host_millis));
    mav_commands::serviceInbox();
    mav_commands::serviceInbox();

    g_state.control.armed = true;
    g_state.mtx_control->fail_next = 1;
    assert(mav_commands::dispatchArmingCommand(false) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(g_state.control.armed && mav_stream::heartbeats == 0);
    g_state.control.pilot_source_valid = true;
    g_state.control.sp_stamp_ms = host_millis;
    g_state.control.sp_forward = .4f;
    assert(mav_commands::dispatchArmingCommand(false) == MAV_RESULT_ACCEPTED);
    assert(!g_state.control.pilot_source_valid && !g_state.control.sp_stamp_ms &&
           g_state.control.sp_forward == 0);
    g_state.control.pilot_source_valid = true;
    g_state.control.sp_stamp_ms = host_millis;
    g_state.control.sp_throttle = .4f;
    assert(mav_commands::dispatchArmingCommand(true) == MAV_RESULT_ACCEPTED);
    assert(!g_state.control.pilot_source_valid && !g_state.control.sp_stamp_ms &&
           g_state.control.sp_throttle == 0);
    assert(mav_commands::dispatchArmingCommand(false) == MAV_RESULT_ACCEPTED);
    assert(!g_state.control.armed && mav_stream::heartbeats == 3);
    puts("inbox: bounded drain, freshness, DISARM priority and truthful lock-miss result");
}
