// =============================================================================
//  drivers/espnow_link — implementation (receive-only)
//  Follows the WiFi-STA + fixed-channel ESP-NOW pattern from
//  example/2nd_board_firmware/main.cpp.
// =============================================================================

#include "drivers/espnow_link.h"
#include "drivers/power_senders.h"
#include "config.h"
#include <freertos/FreeRTOS.h>

#if ESPNOW_ENABLE
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

namespace espnow_link {

static portMUX_TYPE s_rx_mux = portMUX_INITIALIZER_UNLOCKED;
static power_senders::Senders s_senders;
static bool     s_armed = false;
static int      s_newcomer = -1;       // a board heard for the first time, not yet told to the operator
static uint32_t s_last_ms = 0;
static bool     s_got = false;
static uint16_t s_hull_pressure = 0;
static uint32_t s_hull_pressure_ms = 0;
static int16_t  s_hull_temp_cdeg = 0;
static uint32_t s_hull_temp_ms = 0;
static bool     s_hull_temp_got = false;
// The kill frame carries no sequence number, but the power board sends it every
// 1000/ESPNOW_TX_HZ ms. A frame arriving later than two periods after the last one
// means at least one was lost; s_gap_max_ms is the longest silence since boot.
static uint32_t s_gaps = 0;
static uint32_t s_gap_max_ms = 0;

// arduino-esp32 2.0.17 RX callback signature.
static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    if (len == (int)sizeof(espnow_hull_temp_t) && data[0] == ESPNOW_HULL_TEMP_MAGIC) {
        espnow_hull_temp_t temp;
        memcpy(&temp, data, sizeof(temp));
        if (temp.version != ESPNOW_HULL_TEMP_VERSION ||
            temp.temp_cdeg < ESPNOW_HULL_TEMP_MIN || temp.temp_cdeg > ESPNOW_HULL_TEMP_MAX) return;
        const uint32_t received_ms = millis();
        portENTER_CRITICAL(&s_rx_mux);
        s_hull_temp_cdeg = temp.temp_cdeg;
        s_hull_temp_ms = received_ms;
        s_hull_temp_got = true;
        portEXIT_CRITICAL(&s_rx_mux);
        return;
    }
    if (len == (int)sizeof(espnow_hull_pressure_t)) {
        espnow_hull_pressure_t pressure;
        memcpy(&pressure, data, sizeof(pressure));
        if (pressure.magic != ESPNOW_HULL_PRESSURE_MAGIC ||
            pressure.version != ESPNOW_HULL_PRESSURE_VERSION ||
            pressure.pressure_dhpa < ESPNOW_HULL_PRESSURE_MIN ||
            pressure.pressure_dhpa > ESPNOW_HULL_PRESSURE_MAX) return;
        const uint32_t received_ms = millis();
        portENTER_CRITICAL(&s_rx_mux);
        s_hull_pressure = pressure.pressure_dhpa;
        s_hull_pressure_ms = received_ms;
        portEXIT_CRITICAL(&s_rx_mux);
        return;
    }
    if (len < (int)sizeof(FromSecond)) return;
    FromSecond p;
    memcpy(&p, data, sizeof(p));
    if (p.magic != MAGIC) return;
    // A voltage that is not one must read as absent (0), never as NaN: every
    // comparison with NaN is false, so it switched the low-battery failsafe and
    // the pack compensation off. The kill code beside it is still good.
    if (!(p.aux_voltage >= 0.0f && p.aux_voltage <= ESPNOW_AUX_VOLT_MAX)) p.aux_voltage = 0.0f;
    const uint32_t received_ms = millis();
    portENTER_CRITICAL(&s_rx_mux);
    if (s_got) {
        const uint32_t since = received_ms - s_last_ms;
        if (since > 2u * (1000u / ESPNOW_TX_HZ)) ++s_gaps;
        if (since > s_gap_max_ms) s_gap_max_ms = since;
    }
    if (s_senders.heard(mac, p.thruster_kill, p.aux_voltage, received_ms, s_armed) && s_got) s_newcomer = 1;
    s_last_ms = received_ms;
    s_got = true;
    portEXIT_CRITICAL(&s_rx_mux);
}

bool begin() {
#ifdef SROT_QEMU_BOOT
    return false;          // QEMU has no Wi-Fi PHY: the no-link path, as with no second board
#endif
    // The delayed Arduino STA_START event reapplies this cached sleep setting.
    WiFi.setSleep(false);
    if (!WiFi.mode(WIFI_STA)) return false;
    // Pin to the 2nd board's channel (native call — the Arduino API can't force it).
    if (esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
    if (esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK) return false;
    if (esp_now_init() != ESP_OK) return false;
    if (esp_now_register_recv_cb(onRecv) != ESP_OK) {
        esp_now_deinit();
        return false;
    }
    return true;
}

void poll(bool& kill, float& aux_v, bool& fresh, bool& encoder_fault, bool armed) {
    // WiFi's callback and the consumer take one coherent value/stamp snapshot.
    portENTER_CRITICAL(&s_rx_mux);
    s_armed = armed;
    const power_senders::Senders senders = s_senders;
    portEXIT_CRITICAL(&s_rx_mux);
    uint8_t kill_code = ESPNOW_KILL_CLEAR;
    // Read the clock after the snapshot: a callback between an earlier clock
    // read and the lock could otherwise make a new packet appear UINT32-old.
    fresh = senders.now(millis(), ESPNOW_STALE_MS, ESPNOW_KILL_CLEAR, kill_code, aux_v);
    kill = fresh && (kill_code != ESPNOW_KILL_CLEAR);
    encoder_fault = fresh && (kill_code == ESPNOW_KILL_ENCODER_FAULT);
}

bool newcomer(char* text, size_t size) {
    portENTER_CRITICAL(&s_rx_mux);
    const bool any = s_newcomer >= 0;
    s_newcomer = -1;
    const power_senders::Senders senders = s_senders;
    portEXIT_CRITICAL(&s_rx_mux);
    if (!any) return false;
    const uint32_t now = millis();
    int at = snprintf(text, size, "%d POWER BOARDS:", senders.onAir(now, ESPNOW_STALE_MS));
    for (int i = 0; i < power_senders::Senders::KEPT && at > 0 && at < int(size); ++i) {
        const power_senders::Sender& s = senders[i];
        if (s.used && now - s.heard_ms < ESPNOW_STALE_MS)
            at += snprintf(text + at, size - at, " %02X%02X%s%s", s.mac[4], s.mac[5], s.code == ESPNOW_KILL_CLEAR ? " on" : " CUT", s.ours ? "" : " ignored");
    }
    return true;
}

uint32_t gaps() {
    portENTER_CRITICAL(&s_rx_mux);
    const uint32_t n = s_gaps;
    portEXIT_CRITICAL(&s_rx_mux);
    return n;
}

uint32_t gapMaxMs() {
    portENTER_CRITICAL(&s_rx_mux);
    const uint32_t n = s_gap_max_ms;
    portEXIT_CRITICAL(&s_rx_mux);
    return n;
}

uint16_t hullPressure() {
    portENTER_CRITICAL(&s_rx_mux);
    const uint16_t pressure = s_hull_pressure;
    const uint32_t received_ms = s_hull_pressure_ms;
    portEXIT_CRITICAL(&s_rx_mux);
    return millis() - received_ms < ESPNOW_HULL_PRESSURE_STALE_MS ? pressure : 0;
}

bool hullTemperature(int16_t& temp_cdeg) {
    portENTER_CRITICAL(&s_rx_mux);
    const int16_t t = s_hull_temp_cdeg;
    const uint32_t received_ms = s_hull_temp_ms;
    const bool got = s_hull_temp_got;
    portEXIT_CRITICAL(&s_rx_mux);
    temp_cdeg = t;
    return got && millis() - received_ms < ESPNOW_HULL_PRESSURE_STALE_MS;
}

}  // namespace espnow_link

#else  // ESPNOW_ENABLE == 0

namespace espnow_link {
bool begin() { return false; }
bool newcomer(char*, size_t) { return false; }
void poll(bool& kill, float& aux_v, bool& fresh, bool& encoder_fault, bool) {
    kill = false; aux_v = 0; fresh = false; encoder_fault = false;
}
uint16_t hullPressure() { return 0; }
bool hullTemperature(int16_t& temp_cdeg) { temp_cdeg = 0; return false; }
uint32_t gaps() { return 0; }
uint32_t gapMaxMs() { return 0; }
}  // namespace espnow_link

#endif
