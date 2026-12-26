#pragma once

// =============================================================================
//  comms/mission — MAVLink mission upload/download (standard MISSION_* protocol)
//
//  Implements the standard MISSION_* handshake so QGC/BlueOS can upload and
//  download a waypoint mission over MAVLink. LoRa mission upload is an extra,
//  parallel path (drivers/lora_mission). Only MAV_MISSION_TYPE_MISSION is stored.
//  Replies use the requester's system/component IDs as their destination. Upload
//  item requests and terminal ACKs retain the initiating peer for the session.
//  Storage/transfer support does not imply a waypoint-execution consumer.
// =============================================================================

#include <Arduino.h>
#include "comms/mavlink_bridge.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/path_leg.h"
#endif

namespace mission {

constexpr uint16_t MAX_ITEMS = 32;      // a line's points (control/path_leg.h, MOST); 38 bytes each

// Dispatch a mission-related message. Returns true if it was a mission message.
bool handle(const mavlink_message_t& msg);

// Number of stored mission items.
uint16_t count();
bool getItem(uint16_t seq, mavlink_mission_item_int_t& out);

#ifdef SROT_FUSED_DISTANCE
// The stored mission as a line to swim. False unless every item is a waypoint in MAV_FRAME_LOCAL_FRD, there are `points` of them and
// their check is `check` (docs/TRAJECTORY.md). `out` may be null: only looked at.
bool path(unsigned points, uint32_t check, path_leg::Points* out);
#endif

}  // namespace mission
