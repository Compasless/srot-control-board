#include <vector>
#include <cassert>
#include <cstdio>
#include "comms/mission.h"
#include "config.h"
static std::vector<mavlink_message_t> sent;
namespace mav { bool tx(const mavlink_message_t& m) { sent.push_back(m); return true; } }
static void reply(unsigned id, uint8_t sys=255, uint8_t comp=190) {
    assert(sent.size()==1 && sent[0].msgid==id);
    const auto m=sent[0]; sent.clear();
    assert(m.sysid==MAV_SYSTEM_ID && m.compid==MAV_COMPONENT_ID);
    uint8_t ts=0,tc=0;
    switch (id) {
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
        mavlink_mission_request_int_t x; mavlink_msg_mission_request_int_decode(&m,&x);
        ts=x.target_system; tc=x.target_component; break; }
    case MAVLINK_MSG_ID_MISSION_ACK: {
        mavlink_mission_ack_t x; mavlink_msg_mission_ack_decode(&m,&x);
        ts=x.target_system; tc=x.target_component; break; }
    case MAVLINK_MSG_ID_MISSION_COUNT: {
        mavlink_mission_count_t x; mavlink_msg_mission_count_decode(&m,&x);
        ts=x.target_system; tc=x.target_component; break; }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t x; mavlink_msg_mission_item_int_decode(&m,&x);
        ts=x.target_system; tc=x.target_component; break; }
    default: assert(false);
    }
    assert(ts==sys && tc==comp);
}
static void item(uint8_t sys, uint8_t comp, uint8_t target, uint16_t seq) {
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack(sys,comp,&m,target,1,seq,MAV_FRAME_LOCAL_NED,
        MAV_CMD_NAV_WAYPOINT,1,1,0,0,0,0,10000,20000,2,MAV_MISSION_TYPE_MISSION);
    assert(mission::handle(m));
}
int main() {
    mavlink_message_t m;
    mavlink_msg_mission_count_pack(255,190,&m,1,1,2,MAV_MISSION_TYPE_MISSION,0);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_REQUEST_INT);
    item(254,191,1,0); assert(sent.empty()); // another peer cannot supply this upload
    item(255,190,2,0); assert(sent.empty()); // addressed elsewhere
    item(255,190,1,1); reply(MAVLINK_MSG_ID_MISSION_REQUEST_INT); // re-request expected item
    item(255,190,1,0); reply(MAVLINK_MSG_ID_MISSION_REQUEST_INT);
    item(255,190,1,1); reply(MAVLINK_MSG_ID_MISSION_ACK);
    assert(mission::count()==2);
    mavlink_msg_mission_request_list_pack(254,191,&m,1,1,MAV_MISSION_TYPE_MISSION);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_COUNT,254,191);
    mavlink_msg_mission_request_int_pack(254,191,&m,1,1,0,MAV_MISSION_TYPE_MISSION);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_ITEM_INT,254,191);
    mavlink_msg_mission_request_pack(255,190,&m,1,1,1,MAV_MISSION_TYPE_MISSION);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    mavlink_msg_mission_request_int_pack(255,190,&m,1,1,20,MAV_MISSION_TYPE_MISSION);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_ACK);
    mavlink_msg_mission_clear_all_pack(255,190,&m,2,1,MAV_MISSION_TYPE_MISSION);
    mission::handle(m); assert(sent.empty() && mission::count()==2);
    mavlink_msg_mission_clear_all_pack(254,191,&m,1,1,MAV_MISSION_TYPE_MISSION);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_ACK,254,191); assert(mission::count()==0);
    mavlink_msg_mission_count_pack(254,191,&m,1,1,0,MAV_MISSION_TYPE_MISSION,0);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_ACK,254,191);
    mavlink_msg_mission_count_pack(255,190,&m,1,1,65,MAV_MISSION_TYPE_MISSION,0);
    mission::handle(m); reply(MAVLINK_MSG_ID_MISSION_ACK);
    puts("mission: requester destinations, upload ownership, retransmit and target filtering");
}
