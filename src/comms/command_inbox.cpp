#include "comms/command_inbox.h"
#include "config.h"
#include <freertos/FreeRTOS.h>

namespace command_inbox {
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Entry s_entries[CAPACITY];
static uint8_t s_head = 0, s_count = 0;
static Entry s_disarm;
static bool s_disarm_pending = false;

static bool isDisarm(const mavlink_message_t& m) {
    if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
        const uint8_t target = mavlink_msg_command_long_get_target_system(&m);
        return (!target || target == MAV_SYSTEM_ID) &&
               mavlink_msg_command_long_get_command(&m) == MAV_CMD_COMPONENT_ARM_DISARM &&
               mavlink_msg_command_long_get_param1(&m) == 0.0f;
    }
    if (m.msgid == MAVLINK_MSG_ID_COMMAND_INT) {
        const uint8_t target = mavlink_msg_command_int_get_target_system(&m);
        return (!target || target == MAV_SYSTEM_ID) &&
               mavlink_msg_command_int_get_command(&m) == MAV_CMD_COMPONENT_ARM_DISARM &&
               mavlink_msg_command_int_get_param1(&m) == 0.0f;
    }
    return false;
}

bool push(const mavlink_message_t& message, uint32_t received_ms, Origin origin) {
    bool accepted = false;
    const bool disarm = isDisarm(message);
    // Copy a bounded record only. Never dispatch, wait for I/O, or take a state
    // mutex while holding the spinlock. Static storage cannot fail at startup.
    portENTER_CRITICAL(&s_mux);
    if (disarm && !s_disarm_pending) {
        s_disarm = {message, received_ms, origin, false};
        s_disarm_pending = true;
        for (uint8_t i = 0; i < s_count; ++i) {
            Entry& queued = s_entries[(s_head + i) % CAPACITY];
            const uint32_t id = queued.message.msgid;
            queued.cancelled = id == MAVLINK_MSG_ID_COMMAND_LONG || id == MAVLINK_MSG_ID_COMMAND_INT ||
                               id == MAVLINK_MSG_ID_SET_MODE || id == MAVLINK_MSG_ID_MANUAL_CONTROL;
        }
        accepted = true;
    } else if (!disarm && s_count < CAPACITY) {
        Entry& slot = s_entries[(s_head+s_count)%CAPACITY];
        slot = {message, received_ms, origin, false};
        ++s_count;
        accepted = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return accepted;
}

bool pop(Entry& entry) {
    bool available = false;
    portENTER_CRITICAL(&s_mux);
    if (s_disarm_pending) {
        entry = s_disarm;
        s_disarm_pending = false;
        available = true;
    } else if (s_count) {
        entry = s_entries[s_head];
        s_head = (s_head+1)%CAPACITY;
        --s_count;
        available = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return available;
}
} // namespace command_inbox
