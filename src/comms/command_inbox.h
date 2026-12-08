#pragma once

#include "comms/mavlink_bridge.h"

// Cross-task inbound messages. Only Task_MAVLink dispatches them. The full MAVLink
// source/target fields and receive timestamp survive the handoff; replies retain
// the existing UART plus enabled LoRa-tap route.
namespace command_inbox {
enum class Origin : uint8_t { LORA = 1 };
struct Entry {
    mavlink_message_t message;
    uint32_t received_ms;
    Origin origin;
    bool cancelled;
};
constexpr uint8_t CAPACITY = 4;
bool push(const mavlink_message_t& message, uint32_t received_ms, Origin origin);
bool pop(Entry& entry);
} // namespace command_inbox
