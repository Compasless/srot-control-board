#include "comms/command_inbox.h"
#include <freertos/FreeRTOS.h>

namespace command_inbox {
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Entry s_entries[CAPACITY];
static uint8_t s_head = 0, s_count = 0;

bool push(const mavlink_message_t& message, uint32_t received_ms, Origin origin) {
    bool accepted = false;
    // Copy a bounded record only. Never dispatch, wait for I/O, or take a state
    // mutex while holding the spinlock. Static storage cannot fail at startup.
    portENTER_CRITICAL(&s_mux);
    if (s_count < CAPACITY) {
        Entry& slot = s_entries[(s_head+s_count)%CAPACITY];
        slot.message = message;
        slot.received_ms = received_ms;
        slot.origin = origin;
        ++s_count;
        accepted = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return accepted;
}

bool pop(Entry& entry) {
    bool available = false;
    portENTER_CRITICAL(&s_mux);
    if (s_count) {
        entry = s_entries[s_head];
        s_head = (s_head+1)%CAPACITY;
        --s_count;
        available = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return available;
}
} // namespace command_inbox
