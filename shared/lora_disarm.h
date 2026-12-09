#pragma once

#include <cmath>
#include <ardupilotmega/mavlink.h>

// Match only a well-formed DISARM for this vehicle before evicting queued intent.
inline bool is_lora_disarm(const mavlink_message_t& message, uint8_t system_id, uint8_t component_id) {
    switch (message.msgid) {
        case MAVLINK_MSG_ID_COMMAND_LONG: {
            mavlink_command_long_t cmd;
            mavlink_msg_command_long_decode(&message, &cmd);
            return cmd.command == MAV_CMD_COMPONENT_ARM_DISARM &&
                   (!cmd.target_system || cmd.target_system == system_id) &&
                   (!cmd.target_component || cmd.target_component == component_id) && cmd.param1 == 0.0f &&
                   std::isfinite(cmd.param2) && std::isfinite(cmd.param3) && std::isfinite(cmd.param4) &&
                   std::isfinite(cmd.param5) && std::isfinite(cmd.param6) && std::isfinite(cmd.param7);
        }
        case MAVLINK_MSG_ID_COMMAND_INT: {
            mavlink_command_int_t cmd;
            mavlink_msg_command_int_decode(&message, &cmd);
            return cmd.command == MAV_CMD_COMPONENT_ARM_DISARM &&
                   (!cmd.target_system || cmd.target_system == system_id) &&
                   (!cmd.target_component || cmd.target_component == component_id) && cmd.param1 == 0.0f &&
                   std::isfinite(cmd.param2) && std::isfinite(cmd.param3) && std::isfinite(cmd.param4) &&
                   std::isfinite(cmd.z);
        }
        default:
            return false;
    }
}
