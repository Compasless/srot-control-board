#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "drivers/espnow_link.h"
#include "drivers/hull_pressure_gauge.h"
#include "esp_now.h"
#include "config.h"
#include "WiFi.h"
int main() {
    assert(espnow_link::begin() && host_esp_rx);
    WiFi.finishStationStart();
    assert(!WiFi.sleep && host_wifi_effective_sleep == WIFI_PS_NONE);
    for (int* error : {&host_wifi_channel_error, &host_wifi_ps_error,
                      &host_esp_init_error, &host_esp_callback_error}) {
        *error = 1;
        assert(!espnow_link::begin());
        *error = 0;
    }
    assert(host_esp_deinit_count == 1);
    host_wifi_mode_ok = false;
    assert(!espnow_link::begin());
    host_wifi_mode_ok = true;
    assert(espnow_link::begin() && host_esp_rx);
    assert(espnow_link::begin()); // An already-disabled sleep preference is valid.
    assert(espnow_link::hullPressure() == 0);
    {   // Hull air temperature: absent until heard, then fresh, then stale; a bad
        // version or an out-of-range value is dropped; it never touches the pressure.
        int16_t t = 1;
        assert(!espnow_link::hullTemperature(t));
        espnow_hull_temp_t temp{ESPNOW_HULL_TEMP_MAGIC, ESPNOW_HULL_TEMP_VERSION, 2508};
        host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&temp), sizeof(temp));
        assert(espnow_link::hullTemperature(t) && t == 2508);
        assert(espnow_link::hullPressure() == 0);
        temp.temp_cdeg = 9000;
        host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&temp), sizeof(temp));
        temp.temp_cdeg = 3000; ++temp.version;
        host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&temp), sizeof(temp));
        assert(espnow_link::hullTemperature(t) && t == 2508);
        host_millis += ESPNOW_HULL_PRESSURE_STALE_MS;
        assert(!espnow_link::hullTemperature(t));
    }
    for (uint8_t code: {0,1,2,255}) {
        espnow_from_second_t packet{0x53,code,16.0f};
        host_millis+=10;
        host_esp_rx(nullptr,(const uint8_t*)&packet,sizeof(packet));
        bool kill=false,fresh=false,fault=false; float volts=0;
        espnow_link::poll(kill,volts,fresh,fault);
        assert(fresh && volts==16.0f);
        assert(kill==(code!=0)); assert(fault==(code==2));
        host_millis+=ESPNOW_STALE_MS;
        espnow_link::poll(kill,volts,fresh,fault);
        assert(!fresh && !kill && !fault);
    }
    {   // Who says CUT. Disarmed, any board does; armed, only one heard before arming, and a stranger is named, once.
        const uint8_t ours[6] = {1, 2, 3, 4, 0xAB, 0x01}, spare[6] = {1, 2, 3, 4, 0xCD, 0x02};
        const espnow_from_second_t on{ESPNOW_MSG_MAGIC, ESPNOW_KILL_CLEAR, 15.0f}, cut{ESPNOW_MSG_MAGIC, ESPNOW_KILL_PHYSICAL, 9.0f};
        auto says = [](const uint8_t* mac, const espnow_from_second_t& p) { host_esp_rx(mac, reinterpret_cast<const uint8_t*>(&p), sizeof(p)); };
        auto state = [](bool armed, float& v) { bool k = false, f = false, x = false; espnow_link::poll(k, v, f, x, armed); return !f ? 'L' : k ? 'C' : 'O'; };
        char who[50]; float v = 0;
        host_millis += ESPNOW_STALE_MS;
        says(ours, on);
        assert(state(false, v) == 'O' && v == 15.0f);
        espnow_link::newcomer(who, sizeof who);
        assert(!espnow_link::newcomer(who, sizeof who));
        assert(state(true, v) == 'O');                       // armed
        says(spare, cut);                                    // a spare is switched on at the poolside
        assert(state(true, v) == 'O' && v == 15.0f);         // the run goes on, on our pack's volts
        assert(espnow_link::newcomer(who, sizeof who) && std::strstr(who, "CD02 CUT ignored") && std::strstr(who, "AB01 on"));
        says(ours, cut);
        assert(state(true, v) == 'C');                       // ours still cuts
        says(ours, on);
        host_millis += ESPNOW_STALE_MS;
        says(spare, on);
        assert(state(true, v) == 'L');                       // ours gone silent is a lost link, whatever the spare says
        says(ours, on); says(spare, cut);
        assert(state(false, v) == 'O');                      // disarmed again: from its next frame, 250 ms on,
        says(spare, cut);
        assert(state(false, v) == 'C');                      // a stranger's CUT refuses arming
        host_millis += ESPNOW_STALE_MS;
    }
    // A voltage that is not one reads as absent, never as NaN: NaN compares false
    // with every threshold and switched the low-battery failsafe off. The kill
    // code in the same frame still counts.
    for (float bad : {NAN, INFINITY, -INFINITY, -1.0f, 1e9f}) {
        const espnow_from_second_t packet{ESPNOW_MSG_MAGIC, ESPNOW_KILL_PHYSICAL, bad};
        host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
        bool k = false, f = false, x = false; float v = 5;
        espnow_link::poll(k, v, f, x);
        assert(v == 0.0f && k && f);
    }
    bool kill = false, fresh = false, fault = false;
    float volts = 0;
    const espnow_from_second_t power{ESPNOW_MSG_MAGIC, ESPNOW_KILL_PHYSICAL, 14.4f};
    host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&power), sizeof(power));
    host_millis += ESPNOW_STALE_MS;
    espnow_hull_pressure_t pressure{ESPNOW_HULL_PRESSURE_MAGIC, ESPNOW_HULL_PRESSURE_VERSION, 10132};
    host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&pressure), sizeof(pressure));
    assert(espnow_link::hullPressure() == 10132);
    const float reference = hull_pressure_gauge::absoluteKpa(espnow_link::hullPressure());
    assert(hull_pressure_gauge::validReference(reference));
    assert(!hull_pressure_gauge::validReference(0.0f));
    assert(!hull_pressure_gauge::validReference(110.1f));
    assert(hull_pressure_gauge::deltaTenthsKpa(10132, reference) == 0);
    assert(hull_pressure_gauge::deltaTenthsKpa(10128, reference) == 0);
    assert(hull_pressure_gauge::deltaTenthsKpa(10137, reference) == 1);
    assert(hull_pressure_gauge::deltaTenthsKpa(10127, reference) == -1);
    assert(hull_pressure_gauge::deltaTenthsKpa(9832, reference) == -30);
    assert(hull_pressure_gauge::deltaTenthsKpa(10332, reference) == 20);
    espnow_link::poll(kill, volts, fresh, fault);
    assert(!fresh && !kill && !fault && volts == 14.4f);

    // A newer legacy power frame neither clears nor refreshes the optional value.
    ++host_millis;
    host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&power), sizeof(power));
    assert(espnow_link::hullPressure() == 10132);
    host_millis += ESPNOW_HULL_PRESSURE_STALE_MS - 2;
    pressure.pressure_dhpa = 0;
    host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&pressure), sizeof(pressure));
    assert(espnow_link::hullPressure() == 10132);
    pressure.pressure_dhpa = 10132;
    ++pressure.version;
    host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&pressure), sizeof(pressure));
    assert(espnow_link::hullPressure() == 10132);
    ++host_millis;
    assert(espnow_link::hullPressure() == 0);

    host_millis = UINT32_MAX - 100;
    pressure.version = ESPNOW_HULL_PRESSURE_VERSION;
    host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&pressure), sizeof(pressure));
    host_millis += 1000;
    assert(espnow_link::hullPressure() == 10132);
    {   // Late kill frames: no sequence number, so lateness against the send period.
        const espnow_from_second_t frame{ESPNOW_MSG_MAGIC, ESPNOW_KILL_CLEAR, 15.0f};
        const auto send = [&](uint32_t after_ms) {
            host_millis += after_ms;
            host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
        };
        send(1);
        const uint32_t base = espnow_link::gaps();
        for (int k = 0; k < 8; ++k) send(1000 / ESPNOW_TX_HZ);       // on time
        send(2 * (1000 / ESPNOW_TX_HZ));                             // exactly two periods
        assert(espnow_link::gaps() == base);
        const espnow_hull_pressure_t gauge{ESPNOW_HULL_PRESSURE_MAGIC, ESPNOW_HULL_PRESSURE_VERSION, 10132};
        host_millis += 100;                                          // a gauge frame between
        host_esp_rx(nullptr, reinterpret_cast<const uint8_t*>(&gauge), sizeof(gauge));
        send(2 * (1000 / ESPNOW_TX_HZ) + 1 - 100);                   // one past two periods
        assert(espnow_link::gaps() == base + 1);
        send(5000);
        assert(espnow_link::gaps() == base + 2 && espnow_link::gapMaxMs() >= 5000);
    }
    puts("ESP-NOW: startup, kill reasons, independent hull pressure and link expiry");
}
