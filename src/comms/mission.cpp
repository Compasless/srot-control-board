// =============================================================================
//  comms/mission — implementation
// =============================================================================

#include "comms/mission.h"
#include "config.h"

namespace mission {

static mavlink_mission_item_int_t s_items[MAX_ITEMS];
static uint16_t s_count = 0;

// Upload session state.
static bool     s_uploading = false;
static uint16_t s_expected = 0;   // total items being uploaded
static uint16_t s_next_req = 0;   // next seq we expect
static uint8_t  s_upload_sysid = 0, s_upload_compid = 0;

static bool addressedToUs(uint8_t system, uint8_t component) {
    return (system == 0 || system == MAV_SYSTEM_ID) &&
           (component == 0 || component == MAV_COMPONENT_ID);
}

uint16_t count() { return s_count; }

bool getItem(uint16_t seq, mavlink_mission_item_int_t& out) {
    if (seq >= s_count) return false;
    out = s_items[seq];
    return true;
}

#ifdef SROT_FUSED_DISTANCE
bool path(unsigned points, uint32_t check, path_leg::Points* out) {
    static_assert(MAX_ITEMS == path_leg::MOST, "as many points as a line may have");
    if (s_uploading || !points || points != s_count || points > path_leg::MOST) return false;
    if (out) out->n = 0;
    int64_t sum = 0;
    for (unsigned i = 0; i < points; ++i) {
        const auto& it = s_items[i];
        if (it.command != MAV_CMD_NAV_WAYPOINT || it.frame != MAV_FRAME_LOCAL_FRD) return false;
        if (fabsf(it.z) > 1000.0f || fabsf(it.param4) > 3600.0f || !(it.param2 >= 0.0f && it.param2 <= 10.0f)) return false;
        const int64_t down = isnan(it.z) ? 999999 : lroundf(it.z * 1000.0f), bow = isnan(it.param4) ? 999999 : lroundf(it.param4 * 100.0f);
        sum += int64_t(i + 1) * (int64_t(it.x) + 3 * int64_t(it.y) + 5 * down + 7 * bow + 11 * lroundf(it.param2 * 1000.0f));
        if (!out) continue;
        out->ahead[i] = it.x * 1e-4f;
        out->right[i] = it.y * 1e-4f;
        out->depth[i] = it.z;
        out->heading[i] = it.param4 * 0.01745329252f;
        out->speed[i] = it.param2;
    }
    if (uint32_t(((sum % 65521) + 65521) % 65521) != check) return false;
    if (out) out->n = uint8_t(points);
    return true;
}
#endif

static void sendRequest(uint16_t seq) {
    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        s_upload_sysid, s_upload_compid, seq, MAV_MISSION_TYPE_MISSION);
    mav::tx(m);
}

static void sendAck(uint8_t type, uint8_t target_system, uint8_t target_component) {
    mavlink_message_t m;
    mavlink_msg_mission_ack_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        target_system, target_component, type, MAV_MISSION_TYPE_MISSION, 0);
    mav::tx(m);
}

static void sendCount(uint8_t target_system, uint8_t target_component) {
    mavlink_message_t m;
    mavlink_msg_mission_count_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        target_system, target_component, s_count, MAV_MISSION_TYPE_MISSION, 0);
    mav::tx(m);
}

static void sendItem(uint16_t seq, uint8_t target_system, uint8_t target_component) {
    if (seq >= s_count) { sendAck(MAV_MISSION_ERROR, target_system, target_component); return; }
    mavlink_message_t m;
    const mavlink_mission_item_int_t& it = s_items[seq];
    mavlink_msg_mission_item_int_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        target_system, target_component, it.seq, it.frame, it.command,
        it.current, it.autocontinue, it.param1, it.param2, it.param3, it.param4,
        it.x, it.y, it.z, MAV_MISSION_TYPE_MISSION);
    mav::tx(m);
}

bool handle(const mavlink_message_t& msg) {
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_MISSION_COUNT: {
            mavlink_mission_count_t mc;
            mavlink_msg_mission_count_decode(&msg, &mc);
            if (!addressedToUs(mc.target_system, mc.target_component)) return true;
            if (mc.mission_type != MAV_MISSION_TYPE_MISSION) { sendAck(MAV_MISSION_UNSUPPORTED, msg.sysid, msg.compid); return true; }
            if (mc.count > MAX_ITEMS) { sendAck(MAV_MISSION_NO_SPACE, msg.sysid, msg.compid); return true; }
            s_uploading = true;
            s_upload_sysid = msg.sysid;
            s_upload_compid = msg.compid;
            s_expected = mc.count;
            s_next_req = 0;
            s_count = 0;
            if (s_expected == 0) { s_uploading = false; sendAck(MAV_MISSION_ACCEPTED, s_upload_sysid, s_upload_compid); }
            else                 sendRequest(0);
            return true;
        }
        case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
            mavlink_mission_item_int_t it;
            mavlink_msg_mission_item_int_decode(&msg, &it);
            if (!addressedToUs(it.target_system, it.target_component)) return true;
            if (!s_uploading || msg.sysid != s_upload_sysid || msg.compid != s_upload_compid)
                return true;   // another station cannot supply this upload's items
            if (it.seq != s_next_req) { sendRequest(s_next_req); return true; }  // re-request
            s_items[it.seq] = it;
            s_next_req++;
            if (s_next_req >= s_expected) {
                s_count = s_expected;
                s_uploading = false;
                sendAck(MAV_MISSION_ACCEPTED, s_upload_sysid, s_upload_compid);
            } else {
                sendRequest(s_next_req);
            }
            return true;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
            mavlink_mission_request_list_t rq;
            mavlink_msg_mission_request_list_decode(&msg, &rq);
            if (!addressedToUs(rq.target_system, rq.target_component)) return true;
            sendCount(msg.sysid, msg.compid);
            return true;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
            mavlink_mission_request_int_t rq;
            mavlink_msg_mission_request_int_decode(&msg, &rq);
            if (!addressedToUs(rq.target_system, rq.target_component)) return true;
            sendItem(rq.seq, msg.sysid, msg.compid);
            return true;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST: {   // legacy download request
            mavlink_mission_request_t rq;
            mavlink_msg_mission_request_decode(&msg, &rq);
            if (!addressedToUs(rq.target_system, rq.target_component)) return true;
            sendItem(rq.seq, msg.sysid, msg.compid);
            return true;
        }
        case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
            mavlink_mission_clear_all_t rq;
            mavlink_msg_mission_clear_all_decode(&msg, &rq);
            if (!addressedToUs(rq.target_system, rq.target_component)) return true;
            s_count = 0;
            s_uploading = false;
            sendAck(MAV_MISSION_ACCEPTED, msg.sysid, msg.compid);
            return true;
        }
        case MAVLINK_MSG_ID_MISSION_ACK:
            return true;   // download-complete ack from GCS — nothing to do
        default:
            return false;
    }
}

}  // namespace mission
