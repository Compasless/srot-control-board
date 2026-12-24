// =============================================================================
//  comms/mavlink_bridge — implementation
// =============================================================================

#include "comms/mavlink_bridge.h"
#include "config.h"
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
#endif
#include <atomic>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace mav {

// Task_MAVLink owns command dispatch and UART0 sends; Task_LoRa_SD enqueues its
// uplink requests. Keep the transport mutex as an independent framing boundary.
// Buffers are local, so callers never share the encode scratch.
static SemaphoreHandle_t txMutex() {
    static SemaphoreHandle_t m = xSemaphoreCreateMutex();
    return m;
}

// --- LoRa downlink tap: length-prefixed replies by priority -----------------
template <size_t Capacity>
struct LoRaRing {
    uint8_t bytes[Capacity];
    size_t head = 0, tail = 0;

    bool empty() const { return head == tail; }
    void clear() { tail = head; }
    void push(const uint8_t* data, uint16_t length) {
        if (length + 1u > (tail + Capacity - head - 1) % Capacity) return;
        append(static_cast<uint8_t>(length));
        for (uint16_t i = 0; i < length; ++i) append(data[i]);
    }
    uint16_t pop(uint8_t* data, uint16_t capacity) {
        if (empty()) return 0;
        const uint16_t length = take();
        for (uint16_t i = 0; i < length; ++i) {
            const uint8_t byte = take();
            if (i < capacity) data[i] = byte;
        }
        return length <= capacity ? length : 0;
    }
private:
    void append(uint8_t byte) { bytes[head] = byte; head = (head + 1) % Capacity; }
    uint8_t take() { const uint8_t byte = bytes[tail]; tail = (tail + 1) % Capacity; return byte; }
};

static LoRaRing<16384> s_bulk;
static LoRaRing<1024> s_priority;
static LoRaRing<768> s_acks;
static uint8_t s_priority_streak = 0;
static std::atomic<bool> s_lora_tap{false};
static SemaphoreHandle_t ringMutex() {
    static SemaphoreHandle_t m = xSemaphoreCreateMutex();
    return m;
}
// Copy whitelisted control-plane messages into the LoRa ring when the tap is on.
static void tapMaybe(const mavlink_message_t& msg, const uint8_t* buf, uint16_t len) {
    if (!s_lora_tap || len > UINT8_MAX) return;
    bool frame_metadata = false;
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_NAMED_VALUE_FLOAT: {
            // Control capabilities and pilot ownership. Decode MAVLink 2 truncated payloads.
            mavlink_named_value_float_t named;
            mavlink_msg_named_value_float_decode(&msg, &named);
            static constexpr char move_cap_name[10] = "MOVE_CAP";
            bool capability = memcmp(named.name, move_cap_name, sizeof(named.name)) == 0;
            static constexpr char pilot_source_name[10] = "PILOT_SRC";
            if (memcmp(named.name, pilot_source_name, sizeof(named.name)) == 0) {
                static uint32_t last_ms = 0;
                static float last_source = -1.0f;
                const bool unchanged = named.value == last_source ||
                    (isnan(named.value) && isnan(last_source));
                // Reserve radio capacity for replies while ownership changes remain immediate.
                if (unchanged && millis() - last_ms < 1000u) break;
                last_ms = millis();
                last_source = named.value;
                capability = true;
            }
            static constexpr char frame_name[10] = "FRAME_ACT";
            if (memcmp(named.name, frame_name, sizeof(named.name)) == 0) {
                static uint32_t last_ms = 0;
                static float last_frame = -1.0f;
                const uint32_t now = millis();
                if (named.value == last_frame && now - last_ms < 5000u) break;
                last_ms = now;
                last_frame = named.value;
                capability = true;
                frame_metadata = true;
            }

            // ESC temperatures, so a station on LoRa alone sees them: the telemetry
            // frame has no room (57 + 60 + 8 ms fill the 125 ms slot). One ESC per
            // frame, each at most every LORA_ESC_TEMP_MS, in the bulk lane behind
            // ACKs and status text: about 1.4 small frames a second for seven ESCs.
            if (memcmp(named.name, "ESC_TEMP", 8) == 0 && named.name[8] >= '1' &&
                named.name[8] <= '8' && named.name[9] == 0 && isfinite(named.value)) {
                static uint32_t last_ms[8] = {};
                static bool sent[8] = {};
                const unsigned i = unsigned(named.name[8] - '1');
                const uint32_t now = millis();
                if (sent[i] && now - last_ms[i] < LORA_ESC_TEMP_MS) break;
                sent[i] = true;
                last_ms[i] = now;
                capability = true;
                frame_metadata = true;
            }

#ifdef SROT_DISTANCE_CONTROL
            static constexpr char distance_cap_name[10] = "DIST_CAP";
            capability |= memcmp(named.name, distance_cap_name, sizeof(named.name)) == 0;
#endif
            if (!capability) break;
        }
        // fall through
        case MAVLINK_MSG_ID_PARAM_VALUE:
        case MAVLINK_MSG_ID_COMMAND_ACK:
        case MAVLINK_MSG_ID_STATUSTEXT:
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            xSemaphoreTake(ringMutex(), portMAX_DELAY);
            if (s_lora_tap) {
                if (msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK) s_acks.push(buf, len);
                else if (msg.msgid == MAVLINK_MSG_ID_PARAM_VALUE || frame_metadata) s_bulk.push(buf, len);
                else s_priority.push(buf, len);
            }
            xSemaphoreGive(ringMutex());
            break;
        default: break;
    }
}

void loraTapEnable(bool on) {
    if (s_lora_tap == on) return;
    xSemaphoreTake(ringMutex(), portMAX_DELAY);
    s_lora_tap = on;
    if (!on) { s_bulk.clear(); s_priority.clear(); s_acks.clear(); s_priority_streak = 0; }
    xSemaphoreGive(ringMutex());
}

uint16_t loraTapPop(uint8_t* buf, uint16_t cap) {
    xSemaphoreTake(ringMutex(), portMAX_DELAY);
    uint16_t len = s_acks.pop(buf, cap);
    // ACKs always win. Give bulk a turn after three priority frames to prevent starvation.
    if (!len && s_priority_streak >= 3) {
        len = s_bulk.pop(buf, cap);
        if (len) s_priority_streak = 0;
    }
    if (!len) {
        len = s_priority.pop(buf, cap);
        if (len && s_priority_streak < 3) ++s_priority_streak;
    }
    if (!len) { len = s_bulk.pop(buf, cap); s_priority_streak = 0; }
    xSemaphoreGive(ringMutex());
    return len;
}

void tapOnly(const mavlink_message_t& msg) {
    if (!s_lora_tap) return;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    tapMaybe(msg, buf, mavlink_msg_to_send_buffer(buf, &msg));
}

int pending() {
    static int empty = 0;                       // the room of an empty buffer: the most ever seen
    const int room = MAVLINK_SERIAL.availableForWrite();
    if (room > empty) empty = room;
    return empty - room;
}

bool tx(const mavlink_message_t& msg) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    tapMaybe(msg, buf, len);
    xSemaphoreTake(txMutex(), portMAX_DELAY);
    // Only write if the whole message fits in the free TX buffer — otherwise the
    // Arduino write() would block until space frees up, stalling the task. Drop instead.
    const int room = MAVLINK_SERIAL.availableForWrite();
    bool ok = room >= (int)len;
#ifdef SROT_ICM42605
    nav_timing::tx(room > 0 ? room : 0, len, msg.msgid == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT,
                   msg.msgid == MAVLINK_MSG_ID_HEARTBEAT);
#endif
    if (ok) MAVLINK_SERIAL.write(buf, len);
    xSemaphoreGive(txMutex());
    return ok;
}

bool txReliable(const mavlink_message_t& msg, uint32_t timeout_ms) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    tapMaybe(msg, buf, len);
    uint32_t start = millis();
    xSemaphoreTake(txMutex(), portMAX_DELAY);
    while ((int)MAVLINK_SERIAL.availableForWrite() < (int)len) {
        if (millis() - start >= timeout_ms) { xSemaphoreGive(txMutex()); return false; }
        vTaskDelay(1);                                       // yield + feed the WDT
    }
    MAVLINK_SERIAL.write(buf, len);
    xSemaphoreGive(txMutex());
    return true;
}

static uint64_t s_rx_good = 0, s_rx_errors = 0;

RxDiagnostics rxDiagnostics() {
    static uint32_t window_ms = 0;
    static uint64_t previous_good = 0, previous_errors = 0;
    static uint16_t drop_rate = 0;
    // The vendored parse_char records a CRC/signature failure after copying its
    // output status. Include that pending error until the next byte consumes it.
    const uint64_t errors = s_rx_errors + mavlink_get_channel_status(MAVLINK_COMM_0)->parse_error;
    const uint32_t now = millis();
    if (now - window_ms >= 1000) {
        const uint64_t bad = errors - previous_errors;
        const uint64_t total = s_rx_good - previous_good + bad;
        drop_rate = total ? (uint16_t)(bad * 10000 / total) : 0;
        window_ms = now;
        previous_good = s_rx_good;
        previous_errors = errors;
    }
    return {drop_rate, (uint16_t)(errors > UINT16_MAX ? UINT16_MAX : errors)};
}

bool poll(mavlink_message_t& out) {
    mavlink_status_t status;
    while (MAVLINK_SERIAL.available()) {
        uint8_t c = (uint8_t)MAVLINK_SERIAL.read();
        const bool received = mavlink_parse_char(MAVLINK_COMM_0, c, &out, &status);
        s_rx_errors += status.packet_rx_drop_count;
        if (received) {
            ++s_rx_good;
            return true;
        }
    }
    return false;
}

}  // namespace mav
